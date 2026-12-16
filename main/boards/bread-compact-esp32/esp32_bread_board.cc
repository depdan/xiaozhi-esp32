#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"
#include "display/oled_display.h"

#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <driver/i2c_master.h>
#include <driver/rmt_tx.h>
#include <driver/rmt_rx.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <lwip/sockets.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <string>

#define TAG "ESP32-XiaoZhi-SmartHub"
#define SMARTHUB_IR_TX_GPIO GPIO_NUM_19
#define SMARTHUB_IR_RX_GPIO GPIO_NUM_18
#define SMARTHUB_LCD_ADDR   0x27

// ==================== NATIVE ESP-IDF IR TRANSMITTER (GPIO 19, 38kHz) ====================
class SmartHubIrTx {
private:
    rmt_channel_handle_t tx_chan_ = nullptr;
    rmt_encoder_handle_t copy_enc_ = nullptr;
    bool ready_ = false;

    static rmt_symbol_word_t sym(uint16_t mark_us, uint16_t space_us) {
        rmt_symbol_word_t s = {};
        s.level0 = 1;
        s.duration0 = mark_us;
        s.level1 = 0;
        s.duration1 = space_us;
        return s;
    }

    void transmit(const std::vector<rmt_symbol_word_t>& symbols) {
        if (!ready_ || symbols.empty()) return;
        gpio_set_level(BUILTIN_LED_GPIO, 1); // Kedip LED biru tanda sinyal IR terpancar!
        rmt_transmit_config_t tx_cfg = {};
        tx_cfg.loop_count = 0;
        if (rmt_transmit(tx_chan_, copy_enc_, symbols.data(),
                         symbols.size() * sizeof(rmt_symbol_word_t), &tx_cfg) == ESP_OK) {
            rmt_tx_wait_all_done(tx_chan_, 500);
        }
        gpio_set_level(BUILTIN_LED_GPIO, 0);
    }

public:
    void Init(gpio_num_t gpio) {
        rmt_tx_channel_config_t chan_cfg = {};
        chan_cfg.gpio_num = gpio;
        chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
        chan_cfg.resolution_hz = 1000000; // 1us per tick
        chan_cfg.mem_block_symbols = 48;  // Hemat RAM internal
        chan_cfg.trans_queue_depth = 1;
        if (rmt_new_tx_channel(&chan_cfg, &tx_chan_) != ESP_OK) {
            ESP_LOGE(TAG, "RMT TX channel init failed");
            return;
        }
        rmt_carrier_config_t carrier_cfg = {};
        carrier_cfg.frequency_hz = 38000;
        carrier_cfg.duty_cycle = 0.45f; // Perkuat daya pancar LED IR KY-005
        carrier_cfg.flags.polarity_active_low = false;
        rmt_apply_carrier(tx_chan_, &carrier_cfg);

        rmt_copy_encoder_config_t enc_cfg = {};
        if (rmt_new_copy_encoder(&enc_cfg, &copy_enc_) != ESP_OK) {
            ESP_LOGE(TAG, "RMT copy encoder init failed");
            return;
        }
        rmt_enable(tx_chan_);
        ready_ = true;
        ESP_LOGI(TAG, "SmartHub IR TX ready on GPIO %d", (int)gpio);
    }

    void SendSamsung(uint32_t code, int repeats = 3) {
        std::vector<rmt_symbol_word_t> seq;
        seq.reserve(34);
        seq.push_back(sym(4500, 4500));
        for (int i = 31; i >= 0; --i) {
            bool bit = (code >> i) & 1U;
            seq.push_back(sym(560, bit ? 1690 : 560));
        }
        seq.push_back(sym(560, 1000));
        for (int r = 0; r < repeats; ++r) {
            transmit(seq);
            if (r + 1 < repeats) vTaskDelay(pdMS_TO_TICKS(40));
        }
    }

    void SendNec(uint32_t code, int repeats = 2) {
        std::vector<rmt_symbol_word_t> seq;
        seq.reserve(34);
        seq.push_back(sym(9000, 4500));
        for (int i = 31; i >= 0; --i) {
            bool bit = (code >> i) & 1U;
            seq.push_back(sym(560, bit ? 1690 : 560));
        }
        seq.push_back(sym(560, 1000));
        for (int r = 0; r < repeats; ++r) {
            transmit(seq);
            if (r + 1 < repeats) vTaskDelay(pdMS_TO_TICKS(40));
        }
    }

    // Sharp AC A705 (13-byte frame, 38kHz, kirim 2x agar akurat)
    void SendSharpAc(bool power_on, int temp_c) {
        if (temp_c < 16) temp_c = 16;
        if (temp_c > 30) temp_c = 30;

        uint8_t state[13] = {
            0xAA, 0x5A, 0xCF, 0x10,
            static_cast<uint8_t>(0xC0 | ((temp_c - 15) & 0x0F)),
            static_cast<uint8_t>(power_on ? 0x11 : 0x21), // Power ON/OFF
            0x22, // Cool mode + Auto fan
            0x00, 0x08, 0x80, 0x00, 0xF0, 0x00
        };
        uint8_t x = 0;
        for (int i = 0; i < 12; ++i) x ^= state[i];
        x ^= (state[12] & 0x0F);
        x ^= (x >> 4);
        state[12] = static_cast<uint8_t>((state[12] & 0x0F) | ((x & 0x0F) << 4));

        std::vector<rmt_symbol_word_t> seq;
        seq.reserve(106);
        seq.push_back(sym(3800, 1900));
        for (int b = 0; b < 13; ++b) {
            for (int bit = 0; bit < 8; ++bit) {
                bool one = (state[b] >> bit) & 1U;
                seq.push_back(sym(435, one ? 1400 : 435));
            }
        }
        seq.push_back(sym(435, 1000));
        transmit(seq);
        vTaskDelay(pdMS_TO_TICKS(60));
        transmit(seq);
    }

    // Tangkap sinyal remote IR fisik via KY-022 (GPIO 18) on-demand (0 RAM saat standby)
    static bool IRAM_ATTR onIrRxDone(rmt_channel_handle_t, const rmt_rx_done_event_data_t* edata, void* user_ctx) {
        auto q = static_cast<QueueHandle_t>(user_ctx);
        BaseType_t woken = pdFALSE;
        xQueueSendFromISR(q, edata, &woken);
        return woken == pdTRUE;
    }

    std::string LearnIr(int timeout_ms = 5000) {
        gpio_set_pull_mode(SMARTHUB_IR_RX_GPIO, GPIO_PULLUP_ONLY);
        rmt_rx_channel_config_t rx_cfg = {};
        rx_cfg.gpio_num = SMARTHUB_IR_RX_GPIO;
        rx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
        rx_cfg.resolution_hz = 1000000;
        rx_cfg.mem_block_symbols = 128; // Tangkap frame panjang (AC / TV / Lampu)
        rmt_channel_handle_t rx_chan = nullptr;
        if (rmt_new_rx_channel(&rx_cfg, &rx_chan) != ESP_OK) {
            return "{\"success\":false,\"message\":\"RMT RX init failed\"}";
        }
        QueueHandle_t q = xQueueCreate(2, sizeof(rmt_rx_done_event_data_t));
        rmt_rx_event_callbacks_t cbs = {};
        cbs.on_recv_done = onIrRxDone;
        rmt_rx_register_event_callbacks(rx_chan, &cbs, q);
        rmt_enable(rx_chan);

        std::vector<rmt_symbol_word_t> raw(128);
        rmt_receive_config_t recv_cfg = {};
        recv_cfg.signal_range_min_ns = 3000;     // Abaikan glitch noise < 3us
        recv_cfg.signal_range_max_ns = 12000000; // Selesai frame jika idle > 12ms

        std::string result = "{\"success\":false,\"message\":\"Timeout: arahkan remote ke KY-022 GPIO 18\"}";
        int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;

        while (esp_timer_get_time() < deadline) {
            xQueueReset(q);
            if (rmt_receive(rx_chan, raw.data(), raw.size() * sizeof(rmt_symbol_word_t), &recv_cfg) != ESP_OK) {
                break;
            }
            int64_t rem_ms = (deadline - esp_timer_get_time()) / 1000LL;
            if (rem_ms <= 0) break;

            rmt_rx_done_event_data_t rx_data = {};
            if (xQueueReceive(q, &rx_data, pdMS_TO_TICKS((uint32_t)rem_ms)) == pdTRUE) {
                // Abaikan noise singkat (< 12 pulsa), lanjut tunggu sinyal remote asli!
                if (rx_data.num_symbols < 12) {
                    continue;
                }
                gpio_set_level(BUILTIN_LED_GPIO, 1);
                const auto* s = rx_data.received_symbols;
                const char* proto = (s[0].duration0 > 7000) ? "NEC"
                                  : (s[0].duration0 > 3500) ? "SAMSUNG"
                                  : "NEC";
                uint32_t code = 0;
                int bits = 0;
                for (int i = 1; i < (int)rx_data.num_symbols && bits < 32; ++i) {
                    uint32_t sp = s[i].duration1;
                    if (sp == 0) break;
                    code <<= 1;
                    if (sp > 900) code |= 1U;
                    bits++;
                }
                char buf[144];
                snprintf(buf, sizeof(buf),
                         "{\"success\":true,\"protocol\":\"%s\",\"code\":\"0x%08lX\",\"pulses\":%u}",
                         proto, (unsigned long)code, (unsigned)rx_data.num_symbols);
                result = buf;
                gpio_set_level(BUILTIN_LED_GPIO, 0);
                break;
            }
        }

        rmt_disable(rx_chan);
        rmt_del_channel(rx_chan);
        vQueueDelete(q);
        return result;
    }
};

// ==================== NATIVE ESP-IDF LCD 1602 I2C (0x27) ====================
class SmartHubLcd {
private:
    i2c_master_dev_handle_t dev_ = nullptr;
    SemaphoreHandle_t mutex_ = nullptr;
    bool ready_ = false;
    uint8_t backlight_ = 0x08;

    void writeByte(uint8_t data) {
        if (!ready_) return;
        uint8_t buf = data | backlight_;
        i2c_master_transmit(dev_, &buf, 1, 50);
    }

    void pulseEnable(uint8_t data) {
        writeByte(data | 0x04);
        esp_rom_delay_us(50);
        writeByte(data & ~0x04);
        esp_rom_delay_us(100);
    }

    void write4Bits(uint8_t val) {
        writeByte(val);
        esp_rom_delay_us(20);
        pulseEnable(val);
    }

    void send(uint8_t value, uint8_t mode) {
        write4Bits((value & 0xF0) | mode);
        write4Bits(((value << 4) & 0xF0) | mode);
    }

public:
    void Init(i2c_master_bus_handle_t bus) {
        if (i2c_master_probe(bus, SMARTHUB_LCD_ADDR, 100) != ESP_OK) {
            ESP_LOGW(TAG, "LCD 1602 not found at 0x27 (skipped)");
            return;
        }
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = SMARTHUB_LCD_ADDR;
        cfg.scl_speed_hz = 50000; // 50kHz sangat stabil untuk PCF8574 + kabel jumper
        if (i2c_master_bus_add_device(bus, &cfg, &dev_) != ESP_OK) return;
        mutex_ = xSemaphoreCreateMutex();
        ready_ = true;

        vTaskDelay(pdMS_TO_TICKS(60));
        writeByte(0x00);
        vTaskDelay(pdMS_TO_TICKS(20));
        // Sequence reset HD44780 4-bit resmi (3x 0x30 lalu 0x20)
        write4Bits(0x30); vTaskDelay(pdMS_TO_TICKS(5));
        write4Bits(0x30); vTaskDelay(pdMS_TO_TICKS(5));
        write4Bits(0x30); vTaskDelay(pdMS_TO_TICKS(2));
        write4Bits(0x20); vTaskDelay(pdMS_TO_TICKS(2)); // Masuk 4-bit mode
        send(0x28, 0);    vTaskDelay(pdMS_TO_TICKS(2)); // 2 lines, 5x8
        send(0x08, 0);    vTaskDelay(pdMS_TO_TICKS(2)); // Display OFF
        send(0x01, 0);    vTaskDelay(pdMS_TO_TICKS(5)); // Clear
        send(0x06, 0);    vTaskDelay(pdMS_TO_TICKS(2)); // Entry mode
        send(0x0C, 0);    vTaskDelay(pdMS_TO_TICKS(2)); // Display ON, cursor OFF
        Print("XIAOZHI SMARTHUB", "Ready - Kamar", true);
        ESP_LOGI(TAG, "LCD 1602 ready at 0x27");
    }

    void Print(const std::string& l1, const std::string& l2, bool power) {
        if (!ready_) return;
        if (mutex_ && xSemaphoreTake(mutex_, pdMS_TO_TICKS(200)) != pdTRUE) return;
        backlight_ = power ? 0x08 : 0x00;
        send(0x01, 0);
        vTaskDelay(pdMS_TO_TICKS(4));
        if (!power) {
            writeByte(0x00);
            if (mutex_) xSemaphoreGive(mutex_);
            return;
        }
        send(0x80, 0);
        for (size_t i = 0; i < l1.size() && i < 16; ++i) send(static_cast<uint8_t>(l1[i]), 1);
        send(0xC0, 0);
        for (size_t i = 0; i < l2.size() && i < 16; ++i) send(static_cast<uint8_t>(l2[i]), 1);
        if (mutex_) xSemaphoreGive(mutex_);
    }
};

// ==================== BOARD CLASS (XIAOZHI + SMARTHUB API) ====================
class CompactWifiBoard : public WifiBoard {
private:
    Button boot_button_;
    Button touch_button_;
    Button asr_button_;

    i2c_master_bus_handle_t display_i2c_bus_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;

    SmartHubIrTx ir_tx_;
    SmartHubLcd lcd_;
    bool oled_power_ = true;
    bool ac_power_ = false;
    int ac_temp_ = 24;

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = {
                .dc_low_on_data = 0,
                .disable_control_phase = 0,
            },
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to initialize OLED display");
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));
        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    void InitializeButtons() {
        gpio_config_t io_conf = {
            .pin_bit_mask = 1ULL << BUILTIN_LED_GPIO,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE
        };
        gpio_config(&io_conf);

        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            gpio_set_level(BUILTIN_LED_GPIO, 1);
            app.ToggleChatState();
        });

        asr_button_.OnClick([this]() {
            std::string wake_word = "你好小智";
            Application::GetInstance().WakeWordInvoke(wake_word);
        });

        touch_button_.OnPressDown([this]() {
            gpio_set_level(BUILTIN_LED_GPIO, 1);
            Application::GetInstance().StartListening();
        });
        touch_button_.OnPressUp([this]() {
            gpio_set_level(BUILTIN_LED_GPIO, 0);
            Application::GetInstance().StopListening();
        });
    }

    void SetOledPower(bool on) {
        oled_power_ = on;
        if (panel_) {
            esp_lcd_panel_disp_on_off(panel_, on);
        }
    }

    // ==================== XIAOZHI MCP TOOLS (KONTROL SUARA SMARTHUB) ====================
    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        auto& mcp = McpServer::GetInstance();

        mcp.AddTool("self.tv.power", "Turn Samsung TV on or off via IR", PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                ir_tx_.SendSamsung(0xE0E040BF, 2);
                lcd_.Print("TV SAMSUNG", "Power Toggle", true);
                return true;
            });

        mcp.AddTool("self.tv.volume_up", "Increase Samsung TV volume", PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                ir_tx_.SendSamsung(0xE0E0E01F, 2);
                lcd_.Print("TV SAMSUNG", "Volume Up", true);
                return true;
            });

        mcp.AddTool("self.tv.volume_down", "Decrease Samsung TV volume", PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                ir_tx_.SendSamsung(0xE0E0D02F, 2);
                lcd_.Print("TV SAMSUNG", "Volume Down", true);
                return true;
            });

        mcp.AddTool("self.tv.youtube", "Open YouTube / SmartHub on Samsung TV", PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                ir_tx_.SendSamsung(0xE0E09E61, 2);
                lcd_.Print("TV SAMSUNG", "Buka YouTube", true);
                return true;
            });

        mcp.AddTool("self.ac.set", "Control Sharp AC power and temperature (16-30 C)",
            PropertyList({
                Property("power", kPropertyTypeBoolean),
                Property("temp", kPropertyTypeInteger, 24, 16, 30)
            }),
            [this](const PropertyList& props) -> ReturnValue {
                ac_power_ = props["power"].value<bool>();
                ac_temp_ = props["temp"].value<int>();
                ir_tx_.SendSharpAc(ac_power_, ac_temp_);
                lcd_.Print(ac_power_ ? "AC SHARP ON" : "AC SHARP OFF",
                           "Suhu: " + std::to_string(ac_temp_) + " C", true);
                return true;
            });

        mcp.AddTool("self.lcd.set", "Display text on 16x2 LCD screen or turn it off",
            PropertyList({
                Property("line1", kPropertyTypeString, std::string("SMARTHUB")),
                Property("line2", kPropertyTypeString, std::string("Kamar Deppp")),
                Property("power", kPropertyTypeBoolean, true)
            }),
            [this](const PropertyList& props) -> ReturnValue {
                lcd_.Print(props["line1"].value<std::string>(),
                           props["line2"].value<std::string>(),
                           props["power"].value<bool>());
                return true;
            });

        mcp.AddTool("self.oled.power", "Turn OLED display on or off",
            PropertyList({ Property("power", kPropertyTypeBoolean) }),
            [this](const PropertyList& props) -> ReturnValue {
                SetOledPower(props["power"].value<bool>());
                return true;
            });

        mcp.AddTool("self.ir.learn", "Capture an IR remote signal using KY-022 receiver on GPIO 18 (4s timeout)",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                lcd_.Print("IR LEARN (4s)", "Tekan Remote...", true);
                std::string res = ir_tx_.LearnIr(4000);
                lcd_.Print("IR LEARN SELESAI", "Siap Dipakai", true);
                return res;
            });

        mcp.AddTool("self.ir.send", "Send a custom 32-bit IR hex code (NEC or SAMSUNG)",
            PropertyList({
                Property("code", kPropertyTypeString, std::string("0xE0E040BF")),
                Property("protocol", kPropertyTypeString, std::string("SAMSUNG"))
            }),
            [this](const PropertyList& props) -> ReturnValue {
                uint32_t code = static_cast<uint32_t>(strtoul(props["code"].value<std::string>().c_str(), nullptr, 0));
                std::string proto = props["protocol"].value<std::string>();
                if (proto == "NEC") ir_tx_.SendNec(code, 2);
                else ir_tx_.SendSamsung(code, 3);
                return true;
            });
    }

public:
    CompactWifiBoard() : WifiBoard(), boot_button_(BOOT_BUTTON_GPIO), touch_button_(TOUCH_BUTTON_GPIO), asr_button_(ASR_BUTTON_GPIO) {
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        ir_tx_.Init(SMARTHUB_IR_TX_GPIO);
        lcd_.Init(display_i2c_bus_);
        InitializeButtons();
        InitializeTools();
    }

    static void udpListenerTask(void* arg) {
        auto* self = static_cast<CompactWifiBoard*>(arg);
        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) { vTaskDelete(nullptr); return; }

        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(8081);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            close(sock);
            vTaskDelete(nullptr);
            return;
        }

        char rx[192];
        char tx[224];
        while (true) {
            sockaddr_in from = {};
            socklen_t from_len = sizeof(from);
            int n = recvfrom(sock, rx, sizeof(rx) - 1, 0, reinterpret_cast<sockaddr*>(&from), &from_len);
            if (n <= 0) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
            rx[n] = '\0';
            std::string cmd(rx);

            if (cmd.rfind("VOL:", 0) == 0) {
                int v = std::atoi(cmd.c_str() + 4);
                if (v < 0) v = 0;
                if (v > 100) v = 100;
                if (auto* c = self->GetAudioCodec()) c->SetOutputVolume(v);
            } else if (cmd.rfind("OLED:", 0) == 0) {
                bool on = cmd.rfind("OLED:ON", 0) == 0;
                self->SetOledPower(on);
                size_t c2 = cmd.find(':', 5);
                if (c2 != std::string::npos && self->display_) {
                    std::string expr = cmd.substr(c2 + 1);
                    if (expr == "cozmo_robot") expr = "cool";
                    else if (expr == "love") expr = "loving";
                    else if (expr == "wink") expr = "winking";
                    self->display_->SetEmotion(expr.c_str());
                }
            } else if (cmd.rfind("LCD:", 0) == 0) {
                bool on = cmd.rfind("LCD:ON:", 0) == 0;
                size_t p1 = cmd.find(':', 4);
                size_t p2 = (p1 != std::string::npos) ? cmd.find(':', p1 + 1) : std::string::npos;
                std::string l1 = (p1 != std::string::npos && p2 != std::string::npos) ? cmd.substr(p1 + 1, p2 - p1 - 1) : "SMARTHUB";
                std::string l2 = (p2 != std::string::npos) ? cmd.substr(p2 + 1) : "";
                self->lcd_.Print(l1, l2, on);
            } else if (cmd.rfind("AC:", 0) == 0) {
                bool on = cmd.rfind("AC:ON", 0) == 0;
                size_t p1 = cmd.find(':', 3);
                if (p1 != std::string::npos) self->ac_temp_ = std::atoi(cmd.c_str() + p1 + 1);
                self->ac_power_ = on;
                self->ir_tx_.SendSharpAc(on, self->ac_temp_);
                self->lcd_.Print(on ? "AC SHARP ON" : "AC SHARP OFF", "Suhu: " + std::to_string(self->ac_temp_) + " C", true);
            } else if (cmd == "IR:LEARN") {
                self->lcd_.Print("IR LEARN (4s)", "Tekan Remote...", true);
                std::string lres = self->ir_tx_.LearnIr(4000);
                self->lcd_.Print("IR LEARN SELESAI", "Siap Dipakai", true);
                sendto(sock, lres.c_str(), lres.size(), 0, reinterpret_cast<sockaddr*>(&from), from_len);
                continue;
            } else if (cmd.rfind("IR:", 0) == 0) {
                size_t p1 = cmd.find(':', 3);
                if (p1 != std::string::npos) {
                    std::string proto = cmd.substr(3, p1 - 3);
                    uint32_t code = static_cast<uint32_t>(strtoul(cmd.c_str() + p1 + 1, nullptr, 0));
                    if (proto == "SHARP") {
                        self->ac_power_ = !self->ac_power_;
                        self->ir_tx_.SendSharpAc(self->ac_power_, self->ac_temp_);
                    } else if (proto == "NEC") {
                        self->ir_tx_.SendNec(code, 2);
                    } else {
                        self->ir_tx_.SendSamsung(code, 3);
                    }
                }
            } else if (cmd == "VOICE:TRIGGER") {
                Application::GetInstance().ToggleChatState();
            }

            int vol = self->GetAudioCodec() ? self->GetAudioCodec()->output_volume() : 70;
            int len = snprintf(tx, sizeof(tx),
                "{\"ok\":true,\"oled\":%s,\"ac_power\":%s,\"ac_temp\":%d,\"volume\":%d}",
                self->oled_power_ ? "true" : "false",
                self->ac_power_ ? "true" : "false",
                self->ac_temp_,
                vol);
            sendto(sock, tx, len, 0, reinterpret_cast<sockaddr*>(&from), from_len);
        }
    }

    virtual void StartNetwork() override {
        WifiBoard::StartNetwork();
        xTaskCreate(udpListenerTask, "smarthub_udp", 2560, this, 4, nullptr);
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT, AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
};

DECLARE_BOARD(CompactWifiBoard);
