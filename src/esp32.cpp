/*
 * ESP32 - Nhận dữ liệu CAN đã xử lý từ STM32 Receiver qua UART và gửi lên Firebase
 * 
 * Kết nối:
 *   ESP32 RX (GPIO16) -> STM32 PA2 (TX)
 *   ESP32 GND         -> STM32 GND
 * 
 * Định dạng nhận:
 *   - Potentiometer: "S1: 3998 (97%)\r\n" hoặc "S2: 2048 (50%)\r\n"
 *   - DHT11:         "Temp: 31C, Humi: 68%\r\n"
 */

/*
 * IoT Gateway - Cloud Bridge Controller
 * Role: IoT Gateway (from system block diagram)
 * 
 * Receives processed sensor data from Gateway (MCU) via UART
 * Transmits data to Cloud Database (Firebase Realtime Database)
 * Provides bridge between CAN bus system and cloud
 * 
 * Data flow:
 *   Gateway (MCU) -[UART 9600]-> IoT Gateway -[WiFi/HTTPS]-> Cloud Database
 *                                                                    |
 *                                                              Dashboard (App)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Firebase_ESP_Client.h>
#include "addons/TokenHelper.h"
#include "addons/RTDBHelper.h"

// ==================== CẤU HÌNH WIFI ====================
#define WIFI_SSID "Miho"
#define WIFI_PASSWORD "321321321"

// ==================== CẤU HÌNH FIREBASE ====================
#define API_KEY "AIzaSyBpKsTSSwL5YK2LdQVwRfNdZXu7li2bcmM"
#define DATABASE_URL "https://tmh28-2f86d-default-rtdb.firebaseio.com/"  // https://your-project.firebaseio.com/

// Firebase Auth (Email/Password)
#define USER_EMAIL "tranminhhuua2@gmail.com"
#define USER_PASSWORD "01686909659n"

// ==================== UART ====================
HardwareSerial STM32Serial(2);

// ==================== BUFFER ====================
#define LINE_BUFFER_SIZE 128
char lineBuffer[LINE_BUFFER_SIZE];
uint8_t lineIndex = 0;

// ==================== FIREBASE OBJECTS ====================
FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig config;

// ==================== BIẾN LƯU TRỮ DỮ LIỆU ====================
float carSpeed = 0;      // Từ S1 (%)
float carRPM = 0;        // Từ S2 (giá trị thô hoặc %)
float carTemp = 0;       // Từ DHT11 (°C)

// ==================== TIMING ====================
unsigned long lastUpdateTime = 0;
unsigned long lastFirebaseSend = 0;
const long FIREBASE_INTERVAL = 2000;  // Gửi Firebase mỗi 2s (giảm tải)

bool signupOK = false;
bool wifiConnected = false;
bool firebaseReadyLogged = false;
bool firebaseNotReadyLogged = false;

// ==================== KẾT NỐI WIFI ====================
void connectWiFi() {
    Serial.print("Đang kết nối WiFi");
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi đã kết nối!");
        Serial.print("IP Address: ");
        Serial.println(WiFi.localIP());
        wifiConnected = true;
    } else {
        Serial.println("\nKhông thể kết nối WiFi!");
        Serial.println("Vẫn có thể nhận dữ liệu từ STM32 (không gửi Firebase)");
        wifiConnected = false;
    }
}

// ==================== CẤU HÌNH FIREBASE ====================
void setupFirebase() {
    Serial.println("Đang cấu hình Firebase...");
    
    config.api_key = API_KEY;
    config.database_url = DATABASE_URL;
    
    // Đăng nhập với Email/Password
    auth.user.email = USER_EMAIL;
    auth.user.password = USER_PASSWORD;
    
    config.token_status_callback = tokenStatusCallback;
    
    Firebase.begin(&config, &auth);
    Firebase.reconnectWiFi(true);
    
    Serial.println("Đang đăng nhập Firebase với Email/Password...");
    signupOK = true;
}

// ==================== PARSE DỮ LIỆU ====================
void parseSTM32Data(char* data) {
    // Parse S1 (Speed) - Format: "S1: 3998 (97%)"
    if (strstr(data, "S1:") != NULL) {
        char* percentStart = strchr(data, '(');
        if (percentStart != NULL) {
            int percent = atoi(percentStart + 1);
            // Chuyển % thành km/h (0-100% = 0-240 km/h)
            carSpeed = (percent / 100.0) * 240.0;
            
            Serial.print("   -> Speed: ");
            Serial.print(carSpeed, 1);
            Serial.println(" km/h");
        }
    }
    
    // Parse S2 (RPM) - Format: "S2: 2048 (50%)"
    else if (strstr(data, "S2:") != NULL) {
        char* percentStart = strchr(data, '(');
        if (percentStart != NULL) {
            int percent = atoi(percentStart + 1);
            // Chuyển % thành RPM (0-100% = 0-8000 RPM)
            carRPM = (percent / 100.0) * 8000.0;
            
            Serial.print("   -> RPM: ");
            Serial.print(carRPM, 0);
            Serial.println(" RPM");
        }
    }
    
    // Parse Temperature - Format: "Temp: 31C, Humi: 68%"
    else if (strstr(data, "Temp:") != NULL) {
        char* tempStart = strstr(data, "Temp:");
        if (tempStart != NULL) {
            carTemp = atoi(tempStart + 6);
            
            Serial.print("   -> Temperature: ");
            Serial.print(carTemp, 0);
            Serial.println(" C");
        }
    }
}

// ==================== ĐỌC DỮ LIỆU TỪ STM32 ====================
void readSTM32Data() {
    while (STM32Serial.available()) {
        char c = STM32Serial.read();
        
        // Nếu gặp ký tự xuống dòng, xử lý dòng
        if (c == '\n' || c == '\r') {
            if (lineIndex > 0) {
                lineBuffer[lineIndex] = '\0'; // Kết thúc chuỗi
                
                // Tính thời gian elapsed
                unsigned long currentTime = millis();
                unsigned long elapsed = currentTime - lastUpdateTime;
                lastUpdateTime = currentTime;
                
                // Hiển thị timestamp và dữ liệu
                Serial.print("[");
                Serial.print(currentTime / 1000);
                Serial.print("s] ");
                Serial.println(lineBuffer);
                
                // Parse dữ liệu
                parseSTM32Data(lineBuffer);
                
                lineIndex = 0; // Reset buffer
            }
        } 
        // Thêm ký tự vào buffer
        else if (lineIndex < LINE_BUFFER_SIZE - 1) {
            lineBuffer[lineIndex++] = c;
        }
    }
}

// ==================== GỬI DỮ LIỆU LÊN FIREBASE ====================
void sendToFirebase() {
    // Dùng async methods (non-blocking, ít tốn memory hơn)
    // Gửi Speed
    if (Firebase.RTDB.setFloatAsync(&fbdo, "carData/speed", carSpeed)) {
        Serial.print("[FB] Speed=" + String(carSpeed, 1));
    } else {
        Serial.print("[FB] Speed ERR");
    }
    
    delay(50); // Delay nhỏ giữa các request
    
    // Gửi RPM
    if (Firebase.RTDB.setFloatAsync(&fbdo, "carData/rpm", carRPM)) {
        Serial.print(" | RPM=" + String(carRPM, 0));
    } else {
        Serial.print(" | RPM ERR");
    }
    
    delay(50);
    
    // Gửi Temperature
    if (Firebase.RTDB.setFloatAsync(&fbdo, "carData/temp", carTemp)) {
        Serial.println(" | Temp=" + String(carTemp, 0) + "C");
    } else {
        Serial.println(" | Temp ERR");
    }
}

// ==================== SETUP ====================
void setup() {
    // UART0 cho debug qua USB
    Serial.begin(9600);
    delay(1000);
    
    Serial.println("========================================");
    Serial.println("ESP32 - CAN Data Logger + Firebase");
    Serial.println("Nhận dữ liệu từ STM32 và gửi lên Firebase");
    Serial.println("========================================");
    
    // UART2 cho nhận từ STM32 (9600 baud, 8N1)
    STM32Serial.begin(9600, SERIAL_8N1, 16, 17);
    Serial.println("Đã khởi tạo UART2 (RX=GPIO16, 9600 baud)");
    
    // Kết nối WiFi
    connectWiFi();
    
    // Cấu hình Firebase
    if (wifiConnected) {
        setupFirebase();
    }
    
    Serial.println("\nĐang chờ dữ liệu từ STM32...\n");
    lineIndex = 0;
}

// ==================== LOOP ====================
void loop() {
    // Đọc dữ liệu từ STM32
    readSTM32Data();
    
    // Gửi dữ liệu lên Firebase định kỳ
    if (wifiConnected && signupOK) {
        if (Firebase.ready()) {
            if (!firebaseReadyLogged) {
                Serial.println("[Firebase] Ready - bắt đầu gửi dữ liệu");
                firebaseReadyLogged = true;
            }
            if (millis() - lastFirebaseSend >= FIREBASE_INTERVAL) {
                lastFirebaseSend = millis();
                sendToFirebase();
            }
        } else {
            if (!firebaseNotReadyLogged) {
                Serial.println("[Firebase] Chưa sẵn sàng, sẽ thử lại...");
                firebaseNotReadyLogged = true;
            }
        }
    }
}
