#include <SPI.h>
#include <ADF4350.h>
#include <AD9834.h>
#include <driver/i2s.h>
#include <math.h>

// Constants
#define PLL_REFERENCE_FREQ 10  // MHz reference clock for ADF4350/ADF4351
#define AD9834_REFERENCE_FREQ 75  // MHz reference clock for AD9834

// Pin Definitions
// ADF4350 Pin Definitions
#define ADF4350_1_LE_PIN 5   // Latch Enable (LE) for ADF4350 #1
#define ADF4350_1_CE_PIN 16  // Chip Enable (CE) for ADF4350 #1
#define ADF4350_1_LD_PIN 34  // Lock Detect (LD) for ADF4350 #1

#define ADF4350_2_LE_PIN 13  // Latch Enable (LE) for ADF4350 #2
#define ADF4350_2_CE_PIN 17  // Chip Enable (CE) for ADF4350 #2
#define ADF4350_2_LD_PIN 35  // Lock Detect (LD) for ADF4350 #2

// AD9834 Pin Definitions
#define AD9834_FSYNC_PIN 15  // Frame Sync (FSYNC) for AD9834

// I2S ADC Pin Definitions
#define I2S_ADC_BCLK 14
#define I2S_ADC_WCLK 27
#define I2S_ADC_DIN 32

// I2S DAC Pin Definitions
#define I2S_DAC_BCLK 26
#define I2S_DAC_WCLK 25
#define I2S_DAC_DOUT 22

// RF Relay Control Pin
#define RF_RELAY_PIN 33  // Pin to control the RF relay

// ADC and DAC Configuration
#define SAMPLE_RATE 48000
#define SAMPLE_BITS 16
#define BUFFER_SIZE 1024

// ADF4350 Instances
ADF4350 ADF1(ADF4350_1_LE_PIN);
ADF4350 ADF2(ADF4350_2_LE_PIN);

// AD9834 Instance
AD9834 *DDS;

// Variables
const uint32_t ADF4350_1_FREQUENCY = 988000000; // 988 MHz
const uint32_t ADF4350_2_FREQUENCY = 1000000000; // 1000 MHz
float AD9834_frequency = 14000000; // Start frequency at 14 MHz

// Buffers for Audio Processing
int16_t adc_buffer[BUFFER_SIZE];
int16_t dac_buffer[BUFFER_SIZE];

// I2S Configuration for ADC
i2s_config_t i2s_adc_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = (i2s_bits_per_sample_t)SAMPLE_BITS,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = BUFFER_SIZE,
    .use_apll = true
};

// I2S Configuration for DAC
i2s_config_t i2s_dac_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = (i2s_bits_per_sample_t)SAMPLE_BITS,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = BUFFER_SIZE,
    .use_apll = true
};

// Pin Configuration for ADC
i2s_pin_config_t i2s_adc_pins = {
    .bck_io_num = I2S_ADC_BCLK,
    .ws_io_num = I2S_ADC_WCLK,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_ADC_DIN
};

// Pin Configuration for DAC
i2s_pin_config_t i2s_dac_pins = {
    .bck_io_num = I2S_DAC_BCLK,
    .ws_io_num = I2S_DAC_WCLK,
    .data_out_num = I2S_DAC_DOUT,
    .data_in_num = I2S_PIN_NO_CHANGE
};

// Initialize ADF4350 Modules
void initializeADF4350(ADF4350 &PLL, uint32_t frequency, int LE_pin, int CE_pin, int LD_pin) {
    // Set CE pin high to enable the module
    pinMode(CE_pin, OUTPUT);
    digitalWrite(CE_pin, HIGH);

    // Initialize ADF4350
    PLL.initialize(frequency, PLL_REFERENCE_FREQ);
    PLL.setRfPower(2); // Set RF output power to 2

    // Check Lock Detect (LD) pin for PLL lock status
    pinMode(LD_pin, INPUT);
    bool pll_locked = digitalRead(LD_pin);

    // Output initialization status
    Serial.printf("ADF4350 initialized on LE pin %d with frequency %.3f MHz\n", LE_pin, frequency / 1e6);
    if (pll_locked) {
        Serial.printf("ADF4350 on LE pin %d is LOCKED\n", LE_pin);
    } else {
        Serial.printf("ADF4350 on LE pin %d is NOT LOCKED\n", LE_pin);
    }
}

void setup() {
    Serial.begin(115200);

    // Initialize SPI
    SPI.begin();

    // Initialize ADF4350 Modules
    initializeADF4350(ADF1, ADF4350_1_FREQUENCY, ADF4350_1_LE_PIN, ADF4350_1_CE_PIN, ADF4350_1_LD_PIN);
    initializeADF4350(ADF2, ADF4350_2_FREQUENCY, ADF4350_2_LE_PIN, ADF4350_2_CE_PIN, ADF4350_2_LD_PIN);

    // Initialize AD9834
    DDS = new AD9834(AD9834_FSYNC_PIN);
    DDS->update_freq(AD9834_frequency); // Set initial frequency
    Serial.printf("AD9834 initialized with %.2f MHz frequency\n", AD9834_frequency / 1e6);

    // Initialize I2S for ADC
    i2s_driver_install(I2S_NUM_1, &i2s_adc_config, 0, NULL);
    i2s_set_pin(I2S_NUM_1, &i2s_adc_pins);

    // Initialize I2S for DAC
    i2s_driver_install(I2S_NUM_0, &i2s_dac_config, 0, NULL);
    i2s_set_pin(I2S_NUM_0, &i2s_dac_pins);

    // Initialize RF relay pin
    pinMode(RF_RELAY_PIN, OUTPUT);
    digitalWrite(RF_RELAY_PIN, LOW); // Ensure relay is off initially

    Serial.println("Initialization complete. Awaiting commands...");
    Serial.println("Commands:");
    Serial.println("AD9834=FREQ (Set AD9834 frequency in MHz)");
    Serial.println("TRANSMIT=ON/OFF (Enable or disable transmission)");
}

void loop() {
    static unsigned long last_check_time = 0; // Timer for periodic checks
    unsigned long current_time = millis();

    // Monitor serial input for commands
    if (Serial.available()) {
        String command = Serial.readStringUntil('\n');

        // Set AD9834 frequency
        if (command.startsWith("AD9834=")) {
            float freq = command.substring(7).toFloat() * 1e6; // Convert MHz to Hz
            if (freq >= 14000000 && freq <= 34000000) {
                AD9834_frequency = freq;
                DDS->update_freq(AD9834_frequency);
                Serial.printf("AD9834 frequency set to %.2f MHz\n", AD9834_frequency / 1e6);
            } else {
                Serial.println("Error: Frequency out of range (14-34 MHz).");
            }
        }

        // Transmit command
        if (command.startsWith("TRANSMIT=")) {
            String state = command.substring(9);
            if (state == "ON") {
                digitalWrite(RF_RELAY_PIN, HIGH); // Turn relay on
                Serial.println("Transmit mode enabled.");
            } else if (state == "OFF") {
                digitalWrite(RF_RELAY_PIN, LOW); // Turn relay off
                Serial.println("Transmit mode disabled.");
            }
        }
    }

    // Periodically check and report lock status (every 500ms)
    if (current_time - last_check_time >= 500) {
        last_check_time = current_time;

        // Check lock status of ADF4350 #1
        bool adf1_locked = digitalRead(ADF4350_1_LD_PIN);
        Serial.printf("ADF4350_1_LOCKED=%d\n", adf1_locked);

        // Check lock status of ADF4350 #2
        bool adf2_locked = digitalRead(ADF4350_2_LD_PIN);
        Serial.printf("ADF4350_2_LOCKED=%d\n", adf2_locked);
    }

    // Process received ADC audio
    size_t bytes_read;
    i2s_read(I2S_NUM_1, adc_buffer, sizeof(adc_buffer), &bytes_read, portMAX_DELAY);

    // Perform quadrature demodulation
    for (int i = 0; i < BUFFER_SIZE; i += 2) {
        int16_t I = adc_buffer[i];      // In-phase channel
        int16_t Q = adc_buffer[i + 1]; // Quadrature channel
        int16_t demodulated = I + Q;   // Example: Simplistic summation for mono audio
        Serial.printf("%d\n", demodulated); // Send demodulated audio over serial
    }

    // Generate quadrature signals for DAC
    for (int i = 0; i < BUFFER_SIZE; i += 2) {
        float mono_audio = sin(i * 2.0 * PI / SAMPLE_RATE); // Example mono input
        dac_buffer[i] = (int16_t)(mono_audio * 32767);      // In-phase
        dac_buffer[i + 1] = (int16_t)(cos(i * 2.0 * PI / SAMPLE_RATE) * 32767); // Quadrature
    }

    // Send quadrature signals to DAC
    size_t bytes_written;
    i2s_write(I2S_NUM_0, dac_buffer, sizeof(dac_buffer), &bytes_written, portMAX_DELAY);
}
