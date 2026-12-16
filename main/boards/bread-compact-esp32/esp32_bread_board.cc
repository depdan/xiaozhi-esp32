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
#include <esp_http_server.h>
#include <driver/i2c_master.h>
#include <driver/rmt_tx.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <cJSON.h>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <string>

#define TAG "ESP32-XiaoZhi-SmartHub"
#define SMARTHUB_IR_TX_GPIO GPIO_NUM_19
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
        carrier_cfg.duty_cycle = 0.33f;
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

    void SendSamsung(uint32_t code, int repeats = 2) {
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
            if (r + 1 < repeats) vTaskDelay(pdMS_TO_TICKS(45));
        }
    }

    void SendNec(uint32_t code) {
        std::vector<rmt_symbol_word_t> seq;
        seq.reserve(34);
        seq.push_back(sym(9000, 4500));
        for (int i = 31; i >= 0; --i) {
            bool bit = (code >> i) & 1U;
            seq.push_back(sym(560, bit ? 1690 : 560));
        }
        seq.push_back(sym(560, 1000));
        transmit(seq);
    }

    // Sharp AC A705 (13-byte frame, 38kHz)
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
    httpd_handle_t httpd_ = nullptr;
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
    }

    // ==================== LOCAL HTTP API FOR SMARTHUB RUST ====================
    static std::string readReqBody(httpd_req_t* req) {
        std::string body;
        if (req->content_len <= 0 || req->content_len > 2048) return body;
        body.resize(req->content_len);
        int ret = httpd_req_recv(req, body.data(), req->content_len);
        if (ret <= 0) body.clear();
        else body.resize(ret);
        return body;
    }

    static esp_err_t sendJson(httpd_req_t* req, const char* json_str) {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
        return httpd_resp_sendstr(req, json_str);
    }

    static esp_err_t httpStatus(httpd_req_t* req) {
        auto* self = static_cast<CompactWifiBoard*>(req->user_ctx);
        char buf[256];
        snprintf(buf, sizeof(buf),
                 "{\"online\":true,\"device\":\"ESP32-XiaoZhi-SmartHub\",\"oled\":%s,\"power\":%s,\"ir\":true,\"ac_power\":%s,\"ac_temp\":%d}",
                 self->oled_power_ ? "true" : "false",
                 self->oled_power_ ? "true" : "false",
                 self->ac_power_ ? "true" : "false",
                 self->ac_temp_);
        return sendJson(req, buf);
    }

    static esp_err_t httpIrSend(httpd_req_t* req) {
        auto* self = static_cast<CompactWifiBoard*>(req->user_ctx);
        auto body = readReqBody(req);
        cJSON* root = cJSON_Parse(body.c_str());
        if (root) {
            const char* code_s = cJSON_GetStringValue(cJSON_GetObjectItem(root, "code"));
            const char* proto_s = cJSON_GetStringValue(cJSON_GetObjectItem(root, "protocol"));
            uint32_t code = code_s ? static_cast<uint32_t>(strtoul(code_s, nullptr, 0)) : 0xE0E040BF;
            std::string proto = proto_s ? proto_s : "SAMSUNG";
            if (proto == "SHARP") {
                self->ac_power_ = !self->ac_power_;
                self->ir_tx_.SendSharpAc(self->ac_power_, self->ac_temp_);
            } else if (proto == "NEC") {
                self->ir_tx_.SendNec(code);
            } else {
                self->ir_tx_.SendSamsung(code, 2);
            }
            cJSON_Delete(root);
        }
        return sendJson(req, "{\"success\":true}");
    }

    static esp_err_t httpAcOn(httpd_req_t* req) {
        auto* self = static_cast<CompactWifiBoard*>(req->user_ctx);
        self->ac_power_ = true;
        self->ir_tx_.SendSharpAc(true, self->ac_temp_);
        self->lcd_.Print("AC SHARP ON", "Suhu: " + std::to_string(self->ac_temp_) + " C", true);
        return sendJson(req, "{\"success\":true,\"power\":true}");
    }

    static esp_err_t httpAcOff(httpd_req_t* req) {
        auto* self = static_cast<CompactWifiBoard*>(req->user_ctx);
        self->ac_power_ = false;
        self->ir_tx_.SendSharpAc(false, self->ac_temp_);
        self->lcd_.Print("AC SHARP OFF", "Standby", true);
        return sendJson(req, "{\"success\":true,\"power\":false}");
    }

    static const char* mapExpressionToXiaoZhi(const std::string& expr) {
        if (expr == "happy") return "happy";
        if (expr == "love") return "loving";
        if (expr == "wink") return "winking";
        if (expr == "angry") return "angry";
        if (expr == "sleepy") return "sleepy";
        if (expr == "surprised") return "surprised";
        if (expr == "cozmo_robot" || expr == "cool") return "cool";
        return "neutral";
    }

    static esp_err_t httpOledUpdate(httpd_req_t* req) {
        auto* self = static_cast<CompactWifiBoard*>(req->user_ctx);
        auto body = readReqBody(req);
        cJSON* root = cJSON_Parse(body.c_str());
        if (root) {
            cJSON* pwr = cJSON_GetObjectItem(root, "power");
            if (cJSON_IsBool(pwr)) self->SetOledPower(cJSON_IsTrue(pwr));

            cJSON* inv = cJSON_GetObjectItem(root, "inverted");
            if (cJSON_IsBool(inv) && self->panel_) {
                esp_lcd_panel_invert_color(self->panel_, cJSON_IsTrue(inv));
            }

            const char* expr = cJSON_GetStringValue(cJSON_GetObjectItem(root, "expression"));
            if (expr && self->display_) {
                self->display_->SetEmotion(mapExpressionToXiaoZhi(expr));
            }

            const char* mode = cJSON_GetStringValue(cJSON_GetObjectItem(root, "screen_mode"));
            const char* custom_txt = cJSON_GetStringValue(cJSON_GetObjectItem(root, "custom_text"));
            if (self->display_ && custom_txt && custom_txt[0] != '\0' && (!mode || strcmp(mode, "custom_text") == 0)) {
                self->display_->SetChatMessage("assistant", custom_txt);
                self->display_->ShowNotification(custom_txt, 3500);
            } else if (self->display_ && mode && strcmp(mode, "system_info") == 0) {
                self->display_->SetStatus("SmartHub Ready");
            }
            cJSON_Delete(root);
        }
        return sendJson(req, "{\"success\":true}");
    }

    static esp_err_t httpLcdUpdate(httpd_req_t* req) {
        auto* self = static_cast<CompactWifiBoard*>(req->user_ctx);
        auto body = readReqBody(req);
        cJSON* root = cJSON_Parse(body.c_str());
        if (root) {
            const char* l1 = cJSON_GetStringValue(cJSON_GetObjectItem(root, "line1"));
            const char* l2 = cJSON_GetStringValue(cJSON_GetObjectItem(root, "line2"));
            cJSON* pwr = cJSON_GetObjectItem(root, "power");
            bool on = cJSON_IsBool(pwr) ? cJSON_IsTrue(pwr) : true;
            self->lcd_.Print(l1 ? l1 : "SMARTHUB RUST", l2 ? l2 : "Kamar Deppp", on);
            cJSON_Delete(root);
        }
        return sendJson(req, "{\"success\":true}");
    }

    static esp_err_t httpVoiceTrigger(httpd_req_t* req) {
        Application::GetInstance().ToggleChatState();
        return sendJson(req, "{\"success\":true,\"message\":\"XiaoZhi triggered\"}");
    }

    void StartSmartHubHttpServer() {
        if (httpd_ != nullptr) return;
        size_t free_heap = esp_get_free_heap_size();
        ESP_LOGI(TAG, "Free heap before SmartHub HTTP: %u bytes", (unsigned)free_heap);
        if (free_heap < 24000) {
            ESP_LOGW(TAG, "Heap ketat (%u B), skip HTTP agar XiaoZhi lancar", (unsigned)free_heap);
            return;
        }
        httpd_config_t config = HTTPD_DEFAULT_CONFIG();
        config.server_port = 80;
        config.max_uri_handlers = 8;
        config.max_open_sockets = 2;     // Hemat ~20KB RAM internal ESP32 biasa!
        config.lru_purge_enable = true;
        config.stack_size = 2560;
        if (httpd_start(&httpd_, &config) != ESP_OK) {
            ESP_LOGW(TAG, "SmartHub HTTP server failed to start");
            return;
        }
        const httpd_uri_t routes[] = {
            {"/status",        HTTP_GET,  httpStatus,       this},
            {"/ir/send",       HTTP_POST, httpIrSend,       this},
            {"/api/ac/on",     HTTP_GET,  httpAcOn,         this},
            {"/api/ac/off",    HTTP_GET,  httpAcOff,        this},
            {"/oled/update",   HTTP_POST, httpOledUpdate,   this},
            {"/lcd/update",    HTTP_POST, httpLcdUpdate,    this},
            {"/voice/trigger", HTTP_POST, httpVoiceTrigger, this},
        };
        for (const auto& r : routes) {
            httpd_register_uri_handler(httpd_, &r);
        }
        ESP_LOGI(TAG, "SmartHub Local HTTP API active on port 80");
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

    virtual void StartNetwork() override {
        WifiBoard::StartNetwork();
        StartSmartHubHttpServer();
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
