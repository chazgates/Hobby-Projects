#include <chrono>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <gpiod.h>
#include <iostream>
#include <linux/spi/spidev.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

// --------------------- User-configurable constants ---------------------

// SPI device for RYLR689
static const char* SPI_DEV = "/dev/spidev0.0";
static const uint32_t SPI_SPEED_HZ = 4000000;   // 4 MHz to start
static const uint8_t  SPI_MODE    = SPI_MODE_0; // CPOL=0, CPHA=0
static const uint8_t  SPI_BITS    = 8;

// GPIOs (BCM numbering) for RYLR689
static const int GPIO_CHIP_INDEX = 0; // "gpiochip0" on RPi
static const int PIN_BUSY   = 24; // input  from radio
static const int PIN_RESET  = 25; // output to radio (active-low)
static const int PIN_RFSW_V1= 5;  // output to radio
static const int PIN_RFSW_V2= 6;  // output to radio

// GPS serial port (after enabling uart5, check with: dmesg | grep tty)
static const char* GPS_TTY = "/dev/ttyAMA2"; // adjust to your actual device
static const speed_t GPS_BAUD = B9600;       // GT-U7 default

// --------------------- Helpers ---------------------

struct SpiDev {
    int fd{-1};
    SpiDev(const char* path, uint32_t speed, uint8_t mode, uint8_t bits) {
        fd = ::open(path, O_RDWR);
        if (fd < 0) throw std::runtime_error(std::string("open SPI: ") + strerror(errno));
        if (ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0) throw std::runtime_error("SPI set mode");
        if (ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0) throw std::runtime_error("SPI set bits");
        if (ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) throw std::runtime_error("SPI set speed");
    }
    ~SpiDev(){ if (fd>=0) ::close(fd); }

    std::vector<uint8_t> xfer(const std::vector<uint8_t>& tx) {
        std::vector<uint8_t> rx(tx.size(), 0);
        struct spi_ioc_transfer tr{};
        tr.tx_buf = reinterpret_cast<unsigned long>(tx.data());
        tr.rx_buf = reinterpret_cast<unsigned long>(rx.data());
        tr.len = tx.size();
        tr.speed_hz = SPI_SPEED_HZ;
        tr.bits_per_word = SPI_BITS;
        tr.cs_change = 0;
        tr.delay_usecs = 0;
        if (ioctl(fd, SPI_IOC_MESSAGE(1), &tr) < 0) {
            throw std::runtime_error(std::string("SPI transfer: ")+strerror(errno));
        }
        return rx;
    }
};

struct Gpio {
    gpiod_chip* chip{nullptr};
    gpiod_line* busy{nullptr};
    gpiod_line* rst{nullptr};
    gpiod_line* v1{nullptr};
    gpiod_line* v2{nullptr};

    Gpio() {
        chip = gpiod_chip_open_by_number(GPIO_CHIP_INDEX);
        if (!chip) throw std::runtime_error("gpiod_chip_open_by_number failed");

        busy = gpiod_chip_get_line(chip, PIN_BUSY);
        rst  = gpiod_chip_get_line(chip, PIN_RESET);
        v1   = gpiod_chip_get_line(chip, PIN_RFSW_V1);
        v2   = gpiod_chip_get_line(chip, PIN_RFSW_V2);
        if (!busy || !rst || !v1 || !v2) throw std::runtime_error("gpiod_chip_get_line failed");

        if (gpiod_line_request_input(busy, "lora_busy") < 0) throw std::runtime_error("request busy input");
        if (gpiod_line_request_output(rst, "lora_reset", 1) < 0) throw std::runtime_error("request reset output");
        if (gpiod_line_request_output(v1, "lora_v1", 0) < 0) throw std::runtime_error("request v1 output");
        if (gpiod_line_request_output(v2, "lora_v2", 0) < 0) throw std::runtime_error("request v2 output");
    }

    ~Gpio(){
        if (busy) gpiod_line_release(busy);
        if (rst)  gpiod_line_release(rst);
        if (v1)   gpiod_line_release(v1);
        if (v2)   gpiod_line_release(v2);
        if (chip) gpiod_chip_close(chip);
    }

    int readBusy() { return gpiod_line_get_value(busy); }

    void setReset(int level){ gpiod_line_set_value(rst, level); } // 1=not reset, 0=reset
    void setRF_RX(){ // RX: V1=1, V2=0
        gpiod_line_set_value(v1, 1);
        gpiod_line_set_value(v2, 0);
    }
    void setRF_TX(){ // TX: V1=0, V2=1
        gpiod_line_set_value(v1, 0);
        gpiod_line_set_value(v2, 1);
    }
    void setRF_Sleep(){ // Sleep: 0,0
        gpiod_line_set_value(v1, 0);
        gpiod_line_set_value(v2, 0);
    }
};

void wait_busy_low(Gpio& g, int timeout_ms=1000){
    auto t0 = std::chrono::steady_clock::now();
    while (g.readBusy() > 0) {
        if (std::chrono::steady_clock::now() - t0 > std::chrono::milliseconds(timeout_ms))
            throw std::runtime_error("Timeout: BUSY stuck high");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void hw_reset(Gpio& g){
    g.setReset(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    g.setReset(1);
    // after reset radio may assert BUSY briefly
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
}

// Open GPS UART at 9600 8N1
int open_gps_serial(const char* dev){
    int fd = ::open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) throw std::runtime_error(std::string("open GPS serial: ")+strerror(errno));

    termios tio{};
    if (tcgetattr(fd, &tio) < 0) throw std::runtime_error("tcgetattr");
    cfmakeraw(&tio);
    cfsetispeed(&tio, GPS_BAUD);
    cfsetospeed(&tio, GPS_BAUD);
    tio.c_cflag |= (CLOCAL | CREAD);    // enable receiver
    tio.c_cflag &= ~CSTOPB;             // 1 stop bit
    tio.c_cflag &= ~CRTSCTS;            // no HW flow
    tio.c_cflag &= ~PARENB;             // no parity
    if (tcsetattr(fd, TCSANOW, &tio) < 0) throw std::runtime_error("tcsetattr");
    tcflush(fd, TCIOFLUSH);
    return fd;
}

// Read one NMEA line (non-blocking, returns "" if none yet)
std::string read_nmea_line(int fd){
    static std::string buf;
    char tmp[256];
    ssize_t n = ::read(fd, tmp, sizeof(tmp));
    if (n > 0){
        buf.append(tmp, tmp + n);
        auto pos = buf.find('\n');
        if (pos != std::string::npos){
            std::string line = buf.substr(0, pos+1);
            buf.erase(0, pos+1);
            return line;
        }
    }
    return {};
}

static bool g_stop=false;
void on_sigint(int){ g_stop=true; }

int main(){
    std::signal(SIGINT, on_sigint);
    try {
        std::cout << "Opening GPIO...\n";
        Gpio gpio;

        std::cout << "Hardware reset LoRa...\n";
        hw_reset(gpio);

        std::cout << "Waiting for BUSY low...\n";
        wait_busy_low(gpio, 200);

        std::cout << "Set RF switch to RX (V1=1, V2=0)...\n";
        gpio.setRF_RX();

        std::cout << "Opening SPI " << SPI_DEV << "...\n";
        SpiDev spi(SPI_DEV, SPI_SPEED_HZ, SPI_MODE, SPI_BITS);

        // Basic SPI "get status" style probe: send an opcode and read back a couple of bytes.
        // LLCC68 usually uses 0xC0 GetStatus, but even if unsupported, a non-constant RX proves wiring.
        std::vector<uint8_t> tx = { 0xC0, 0x00 };
        wait_busy_low(gpio, 500);
        auto rx = spi.xfer(tx);
        std::cout << "LoRa SPI response: ";
        for (auto b : rx) std::cout << "0x" << std::hex << (int)b << " ";
        std::cout << std::dec << "\n";

        std::cout << "Opening GPS UART " << GPS_TTY << " at 9600 8N1...\n";
        int gpsfd = open_gps_serial(GPS_TTY);

        std::cout << "Reading GPS NMEA (Ctrl-C to quit)...\n";
        auto t_last_print = std::chrono::steady_clock::now();
        int printed = 0;

        while (!g_stop){
            // Periodically show LoRa BUSY state (sanity)
            if ((std::chrono::steady_clock::now() - t_last_print) > std::chrono::seconds(1)){
                int busy = gpio.readBusy();
                std::cout << "[LoRa] BUSY=" << busy << "\n";
                t_last_print = std::chrono::steady_clock::now();
            }

            // Read a few GPS lines
            for (int i=0; i<5; ++i){
                std::string line = read_nmea_line(gpsfd);
                if (!line.empty()){
                    // Print only a handful to keep console readable
                    if (line.rfind("$G", 0) == 0) { // common NMEA sentences start with $G
                        std::cout << "[GPS] " << line;
                        if (++printed > 10) printed = 0;
                    }
                }
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        if (gpsfd >= 0) ::close(gpsfd);
        std::cout << "Done.\n";
        return 0;

    } catch (const std::exception& e){
        std::cerr << "ERROR: " << e.what() << "\n";
        return 1;
    }
}
