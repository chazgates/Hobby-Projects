#include "board_peripherals.hpp"

#include <chrono>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <gpiod.h>
#include <iostream>
#include <linux/spi/spidev.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace board {

// --- Configuration: GPIO and SPI details for YOUR board ---

static const char* SPI_DEV_DEFAULT = "/dev/spidev0.0";
static const uint32_t SPI_SPEED_HZ  = 4000000;
static const uint8_t  SPI_MODE      = SPI_MODE_0;
static const uint8_t  SPI_BITS      = 8;

// GPIO (BCM numbering)
static const int GPIO_CHIP_INDEX = 0; // gpiochip0
static const int PIN_BUSY   = 24;
static const int PIN_RESET  = 25;
static const int PIN_RFSW_V1= 5;
static const int PIN_RFSW_V2= 6;

// ----------------- Internal helpers: SPI wrapper -----------------

class SpiDev {
public:
    explicit SpiDev(const std::string& path)
    {
        fd_ = ::open(path.c_str(), O_RDWR);
        if (fd_ < 0)
            throw std::runtime_error("open SPI: " + std::string(strerror(errno)));

        if (ioctl(fd_, SPI_IOC_WR_MODE, &SPI_MODE) < 0)
            throw std::runtime_error("SPI set mode failed");
        if (ioctl(fd_, SPI_IOC_WR_BITS_PER_WORD, &SPI_BITS) < 0)
            throw std::runtime_error("SPI set bits failed");
        if (ioctl(fd_, SPI_IOC_WR_MAX_SPEED_HZ, &SPI_SPEED_HZ) < 0)
            throw std::runtime_error("SPI set speed failed");
    }

    ~SpiDev() {
        if (fd_ >= 0) ::close(fd_);
    }

    std::vector<uint8_t> xfer(const std::vector<uint8_t>& tx)
    {
        std::vector<uint8_t> rx(tx.size(), 0);
        struct spi_ioc_transfer tr{};
        tr.tx_buf        = reinterpret_cast<unsigned long>(tx.data());
        tr.rx_buf        = reinterpret_cast<unsigned long>(rx.data());
        tr.len           = tx.size();
        tr.speed_hz      = SPI_SPEED_HZ;
        tr.bits_per_word = SPI_BITS;
        tr.cs_change     = 0;
        tr.delay_usecs   = 0;

        if (ioctl(fd_, SPI_IOC_MESSAGE(1), &tr) < 0) {
            throw std::runtime_error("SPI transfer failed: " + std::string(strerror(errno)));
        }
        return rx;
    }

private:
    int fd_{-1};
};

// ----------------- Internal helpers: GPIO for LoRa -----------------

struct GpioBundle {
    gpiod_chip* chip {nullptr};
    gpiod_line* busy {nullptr};
    gpiod_line* rst  {nullptr};
    gpiod_line* v1   {nullptr};
    gpiod_line* v2   {nullptr};

    GpioBundle() {
        chip = gpiod_chip_open_by_number(GPIO_CHIP_INDEX);
        if (!chip)
            throw std::runtime_error("gpiod_chip_open_by_number failed");

        busy = gpiod_chip_get_line(chip, PIN_BUSY);
        rst  = gpiod_chip_get_line(chip, PIN_RESET);
        v1   = gpiod_chip_get_line(chip, PIN_RFSW_V1);
        v2   = gpiod_chip_get_line(chip, PIN_RFSW_V2);

        if (!busy || !rst || !v1 || !v2)
            throw std::runtime_error("gpiod_chip_get_line failed");

        if (gpiod_line_request_input(busy, "lora_busy") < 0)
            throw std::runtime_error("request busy input failed");
        if (gpiod_line_request_output(rst, "lora_reset", 1) < 0)
            throw std::runtime_error("request reset output failed");
        if (gpiod_line_request_output(v1, "lora_v1", 0) < 0)
            throw std::runtime_error("request v1 output failed");
        if (gpiod_line_request_output(v2, "lora_v2", 0) < 0)
            throw std::runtime_error("request v2 output failed");
    }

    ~GpioBundle() {
        if (busy) gpiod_line_release(busy);
        if (rst)  gpiod_line_release(rst);
        if (v1)   gpiod_line_release(v1);
        if (v2)   gpiod_line_release(v2);
        if (chip) gpiod_chip_close(chip);
    }

    int busyValue() const {
        return gpiod_line_get_value(busy);
    }

    void setReset(int level) {
        gpiod_line_set_value(rst, level);
    }

    void setRxPath() {
        gpiod_line_set_value(v1, 1);
        gpiod_line_set_value(v2, 0);
    }
    void setTxPath() {
        gpiod_line_set_value(v1, 0);
        gpiod_line_set_value(v2, 1);
    }
    void setSleepPath() {
        gpiod_line_set_value(v1, 0);
        gpiod_line_set_value(v2, 0);
    }
};

static void wait_busy_low(GpioBundle& g, int timeout_ms = 1000)
{
    auto t0 = std::chrono::steady_clock::now();
    while (g.busyValue() > 0) {
        if (std::chrono::steady_clock::now() - t0 > std::chrono::milliseconds(timeout_ms)) {
            throw std::runtime_error("BUSY stuck high");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

static void hw_reset(GpioBundle& g)
{
    g.setReset(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    g.setReset(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
}

// ----------------- LoraRadio implementation -----------------

struct LoraRadio::Impl {
    std::string spiDevPath;
    SpiDev*     spi {nullptr};
    GpioBundle* gpio {nullptr};
    bool        initialized {false};

    explicit Impl(const std::string& dev) : spiDevPath(dev) {}
    ~Impl() {
        delete spi;
        delete gpio;
    }

    bool init() {
        try {
            gpio = new GpioBundle();
            hw_reset(*gpio);
            wait_busy_low(*gpio, 200);
            gpio->setRxPath(); // default to RX path (safe)
            spi  = new SpiDev(spiDevPath);
            initialized = true;
            return true;
        } catch (const std::exception& e) {
            std::cerr << "LoraRadio init error: " << e.what() << "\n";
            return false;
        }
    }

    std::vector<uint8_t> xfer(const std::vector<uint8_t>& tx) {
        if (!initialized || !spi || !gpio)
            throw std::runtime_error("LoraRadio not initialized");
        wait_busy_low(*gpio);
        auto rx = spi->xfer(tx);
        wait_busy_low(*gpio);
        return rx;
    }
};

LoraRadio::LoraRadio(const std::string& spiDev)
    : impl(new Impl(spiDev))
{}

LoraRadio::~LoraRadio() {
    delete impl;
}

bool LoraRadio::init() {
    return impl->init();
}

std::optional<LoraStatus> LoraRadio::getStatus() {
    if (!impl->initialized) return std::nullopt;

    // Example: simple "status" probe opcode 0xC0 + dummy
    std::vector<uint8_t> tx = { 0xC0, 0x00 };
    try {
        auto rx = impl->xfer(tx);
        LoraStatus st;
        st.raw = std::move(rx);
        return st;
    } catch (const std::exception& e) {
        std::cerr << "getStatus error: " << e.what() << "\n";
        return std::nullopt;
    }
}

void LoraRadio::setRxPath()   { if (impl->gpio) impl->gpio->setRxPath(); }
void LoraRadio::setTxPath()   { if (impl->gpio) impl->gpio->setTxPath(); }
void LoraRadio::setSleepPath(){ if (impl->gpio) impl->gpio->setSleepPath(); }

std::vector<uint8_t> LoraRadio::transfer(const std::vector<uint8_t>& tx) {
    return impl->xfer(tx);
}

// ----------------- GPS implementation -----------------

struct GpsReceiver::Impl {
    std::string devPath;
    int         baud;
    int         fd {-1};
    std::string buffer;

    Impl(const std::string& path, int b)
        : devPath(path), baud(b)
    {}

    ~Impl() {
        if (fd >= 0) ::close(fd);
    }

    bool open() {
        if (fd >= 0) return true; // already open

        fd = ::open(devPath.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) {
            std::cerr << "open GPS serial failed: " << strerror(errno) << "\n";
            return false;
        }

        termios tio{};
        if (tcgetattr(fd, &tio) < 0) {
            std::cerr << "tcgetattr failed\n";
            return false;
        }

        cfmakeraw(&tio);

        speed_t speed = B9600;
        if (baud == 4800) speed = B4800;
        else if (baud == 19200) speed = B19200;
        else if (baud == 38400) speed = B38400;
        else if (baud == 115200) speed = B115200;

        cfsetispeed(&tio, speed);
        cfsetospeed(&tio, speed);

        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cflag &= ~CSTOPB;
        tio.c_cflag &= ~CRTSCTS;
        tio.c_cflag &= ~PARENB;

        if (tcsetattr(fd, TCSANOW, &tio) < 0) {
            std::cerr << "tcsetattr failed\n";
            return false;
        }

        tcflush(fd, TCIOFLUSH);
        return true;
    }

    std::optional<std::string> readLine() {
        if (fd < 0) return std::nullopt;

        char tmp[256];
        ssize_t n = ::read(fd, tmp, sizeof(tmp));
        if (n > 0) {
            buffer.append(tmp, tmp + n);
            auto pos = buffer.find('\n');
            if (pos != std::string::npos) {
                std::string line = buffer.substr(0, pos+1);
                buffer.erase(0, pos+1);
                return line;
            }
        }
        return std::nullopt;
    }
};

GpsReceiver::GpsReceiver(const std::string& devPath, int baud)
    : impl(new Impl(devPath, baud))
{}

GpsReceiver::~GpsReceiver() {
    delete impl;
}

bool GpsReceiver::open() {
    return impl->open();
}

std::optional<std::string> GpsReceiver::readLine() {
    return impl->readLine();
}

} // namespace board
