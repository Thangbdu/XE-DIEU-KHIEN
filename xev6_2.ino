#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <PS2X_lib.h> 

// ==========================================
// CẤU HÌNH CHÂN PHẦN CỨNG XE
// ==========================================
// --- BÁNH TRÁI (KÊNH A) ---
const int ENA_1 = 23;  // Chân PWM tốc độ bánh trái
const int IN1_1 = 19;  // Hướng quay bánh trái 1
const int IN2_1 = 18;  // Hướng quay bánh trái 2

// --- BÁNH PHẢI (KÊNH B) ---
const int ENB_1 = 33;  // Chân PWM tốc độ bánh phải
const int IN3_1 = 17;  // Hướng quay bánh phải 1
const int IN4_1 = 4;   // Hướng quay bánh phải 2

// --- TAY CẦM PS2 ---
const int PS2_DAT = 25; 
const int PS2_CMD = 13;
const int PS2_SEL = 27;
const int PS2_CLK = 26;

// --- MẠCH PCA9685 (GIAO TIẾP I2C: SDA=21, SCL=22) ---
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVOMIN  150 // Xung tối thiểu
#define SERVOMAX  600 // Xung tối đa

// 🛑 GIỚI HẠN GÓC AN TOÀN RIÊNG CHO TỪNG SERVO (CHỐNG KẸT CƠ KHÍ)
// Kênh 0: Servo 0 | Kênh 1: Servo 1 | Kênh 2: Servo 2 | Kênh 3: Servo 3
const float minAngles[4] = {0.0, 10.0, 0.0, 0.0};     // Góc an toàn nhỏ nhất
const float maxAngles[4] = {180.0, 170.0, 180.0, 45.0}; // Góc an toàn lớn nhất
const float STEP_SPEED   = 1.5;                         // Tốc độ quay mượt của Servo (điều khiển tay)

// Mặc định ban đầu cả 4 Servo đứng ở góc an toàn khởi tạo
float servoAngles[4] = {90.0, 100.0, 20.0, 0.0};

// ==========================================
// CẤU HÌNH TỐC ĐỘ XE
// ==========================================
#define TOC_DO_PS2   200   // Tốc độ khi bấm/gạt tay cầm PS2

PS2X ps2x; // Đối tượng điều khiển tay cầm PS2

// BIẾN TOÀN CỤC ĐỒNG BỘ GIỮA CÁC LUỒNG FREERTOS
volatile int tocDoYeuCauTrai = 0; // Tốc độ mong muốn bánh trái (-255 đến 255)
volatile int tocDoYeuCauPhai = 0; // Tốc độ mong muốn bánh phải (-255 đến 255)

// ==========================================
// BIẾN CHO CHUỖI DI CHUYỂN TUẦN TỰ SERVO (DÙNG CHUNG CHO SELECT & START)
// ==========================================
bool dangChayTuanTuServo = false;      // Đang chạy chuỗi tuần tự hay không
int  chiSoServoDangChay = 0;           // Servo nào (0-3) đang được di chuyển
unsigned long tGianBatDauServo = 0;    // Mốc thời gian bắt đầu di chuyển servo hiện tại
float gocBatDauTuanTu[4] = {0, 0, 0, 0};   // Góc bắt đầu của servo tại thời điểm bắt đầu di chuyển nó
float gocMucTieuDangChay[4] = {0, 0, 0, 0}; // Góc đích hiện tại đang nhắm tới (nạp tùy theo SELECT hay START)

// Vị trí đích khi bấm SELECT (đổi giá trị tại đây nếu cần)
const float gocMucTieuSelect[4] = {90.0, 10.0, 123.0, 45.0};

// Vị trí đích khi bấm START -> quay về đúng vị trí "setup" ban đầu
const float gocMucTieuSetup[4] = {90.0, 110.0, 1 0.0, 0.0};

// Thời gian để 1 servo đi từ điểm hiện tại -> điểm đích (mỗi servo riêng biệt, chạy lần lượt)
const unsigned long THOI_GIAN_MOI_SERVO_MS = 1000; // 1 giây / servo

// KHAI BÁO PROTOTYPE TASK
void vTaskPS2(void *pvParameters);
void vTaskMotor(void *pvParameters);

// ==========================================
// HÀM ĐIỀU KHIỂN SERVO & IN THÔNG BÁO GÓC
// ==========================================
int degreeToPulse(int degree) {
  return map(degree, 0, 180, SERVOMIN, SERVOMAX);
}

void setServoAngle(uint8_t channel, float angle) {
  float cMin = minAngles[channel];
  float cMax = maxAngles[channel];
  
  angle = constrain(angle, cMin, cMax); // Ép góc trong khoảng an toàn
  int pulse = degreeToPulse((int)angle);
  pwm.setPWM(channel, 0, pulse);
}

// Hàm in trạng thái góc hiện tại của cả 4 Servo
void inToanBoGocServo() {
  Serial.println("------------------------------------------");
  Serial.printf("[SERVO 0]: %.1f° | [SERVO 1]: %.1f° | [SERVO 2]: %.1f° | [SERVO 3]: %.1f°\n", 
                servoAngles[0], servoAngles[1], servoAngles[2], servoAngles[3]);
  Serial.println("------------------------------------------");
}

// LOGIC: Bấm phím / gạt Cần analog + In thông báo góc theo thời gian thực
void updateServoManual(uint8_t channel, bool pressIncrease, bool pressDecrease) {
  float cMin = minAngles[channel];
  float cMax = maxAngles[channel];
  bool gocDaThayDoi = false;

  if (pressIncrease) {
    if (servoAngles[channel] < cMax) {
      servoAngles[channel] += STEP_SPEED;
      if (servoAngles[channel] > cMax) servoAngles[channel] = cMax;
      setServoAngle(channel, servoAngles[channel]);
      gocDaThayDoi = true;
    }
  } 
  else if (pressDecrease) {
    if (servoAngles[channel] > cMin) {
      servoAngles[channel] -= STEP_SPEED;
      if (servoAngles[channel] < cMin) servoAngles[channel] = cMin;
      setServoAngle(channel, servoAngles[channel]);
      gocDaThayDoi = true;
    }
  }

  // Tự động in thông báo riêng cho từng Servo khi tương tác (mỗi 150ms/lần)
  static unsigned long thoiGianInCuoi[4] = {0, 0, 0, 0};
  if (gocDaThayDoi && (millis() - thoiGianInCuoi[channel] > 150)) {
    Serial.printf("-> [SERVO %d] Góc hiện tại: %.1f° (Giới hạn: %.1f° - %.1f°)\n", 
                  channel, servoAngles[channel], cMin, cMax);
    thoiGianInCuoi[channel] = millis();
  }
}

// ==========================================
// CHUỖI DI CHUYỂN TUẦN TỰ 4 SERVO (KHI BẤM SELECT)
// Mỗi servo di chuyển mượt trong đúng 1 giây, xong mới tới servo kế tiếp
// ==========================================
// mucTieu: con trỏ tới mảng 4 góc đích (gocMucTieuSelect hoặc gocMucTieuSetup ...)
void batDauTuanTuServo(const float mucTieu[4]) {
  for (int i = 0; i < 4; i++) {
    gocMucTieuDangChay[i] = mucTieu[i];
  }
  dangChayTuanTuServo = true;
  chiSoServoDangChay = 0;
  gocBatDauTuanTu[0] = servoAngles[0];   // Lưu góc hiện tại làm điểm xuất phát cho servo 0
  tGianBatDauServo = millis();

  Serial.println(">>> BAT DAU DI CHUYEN TUAN TU 4 SERVO");
}

void capNhatTuanTuServo() {
  if (!dangChayTuanTuServo) return;

  int ch = chiSoServoDangChay;
  unsigned long daTroi = millis() - tGianBatDauServo;
  float gocBatDau = gocBatDauTuanTu[ch];
  float gocDich   = gocMucTieuDangChay[ch];

  if (daTroi >= THOI_GIAN_MOI_SERVO_MS) {
    // Hoàn tất servo hiện tại: ép đúng góc đích rồi chuyển sang servo kế tiếp
    servoAngles[ch] = gocDich;
    setServoAngle(ch, gocDich);
    Serial.printf("-> [SERVO %d] Hoan tat, gia tri hien tai: %.1f°\n", ch, gocDich);

    chiSoServoDangChay++;
    if (chiSoServoDangChay >= 4) {
      dangChayTuanTuServo = false;
      Serial.println(">>> DA HOAN TAT DI CHUYEN TUAN TU 4 SERVO");
      inToanBoGocServo();
    } else {
      // Chuẩn bị di chuyển servo kế tiếp trong 1 giây tới
      int chKeTiep = chiSoServoDangChay;
      gocBatDauTuanTu[chKeTiep] = servoAngles[chKeTiep];
      tGianBatDauServo = millis();
    }
  } else {
    // Nội suy tuyến tính góc theo thời gian đã trôi qua (chuyển động mượt trong 1s)
    float tiLe = (float)daTroi / (float)THOI_GIAN_MOI_SERVO_MS;
    float goc = gocBatDau + (gocDich - gocBatDau) * tiLe;
    servoAngles[ch] = goc;
    setServoAngle(ch, goc);
  }
}

// ==========================================
// HÀM ĐIỀU KHIỂN XUẤT TÍN HIỆU ĐỘNG CƠ
// ==========================================
void chayXe(int trai, int phai) {
  trai = constrain(trai, -255, 255);
  phai = constrain(phai, -255, 255);

  // ---- ĐIỀU KHIỂN BÊN TRÁI ----
  analogWrite(ENA_1, abs(trai));
  if (trai > 0) {
    digitalWrite(IN1_1, HIGH); 
    digitalWrite(IN2_1, LOW);  // Quay tiến
  } else if (trai < 0) {
    digitalWrite(IN1_1, LOW);  
    digitalWrite(IN2_1, HIGH); // Quay lùi
  } else {
    digitalWrite(IN1_1, LOW);  
    digitalWrite(IN2_1, LOW);  // Dừng bánh
  }

  // ---- ĐIỀU KHIỂN BÊN PHẢI ----
  analogWrite(ENB_1, abs(phai));
  if (phai > 0) {
    digitalWrite(IN3_1, HIGH); 
    digitalWrite(IN4_1, LOW);  // Quay tiến
  } else if (phai < 0) {
    digitalWrite(IN3_1, LOW);  
    digitalWrite(IN4_1, HIGH); // Quay lùi
  } else {
    digitalWrite(IN3_1, LOW);  
    digitalWrite(IN4_1, LOW);  // Dừng bánh
  }
}

void dungXe() { 
  tocDoYeuCauTrai = 0;
  tocDoYeuCauPhai = 0;
  chayXe(0, 0);
}

// ==========================================
// DI CHUYỂN TUẦN TỰ (BLOCKING) DÙNG RIÊNG TRONG setup()
// Lúc này các Task FreeRTOS CHƯA chạy nên dùng delay() bình thường là an toàn.
// Mỗi servo di chuyển mượt trong 1 giây, xong mới tới servo kế tiếp.
// Vì chưa có phản hồi vị trí thực tế từ servo, giả định vị trí xuất phát
// là góc giữa 90° cho tất cả kênh (vị trí phổ biến khi servo vừa có xung PWM).
// ==========================================
void diChuyenTuanTuLucSetup(const float mucTieu[4]) {
  const float gocGiaDinhBanDau = 90.0;

  for (int ch = 0; ch < 4; ch++) {
    float gocBatDau = constrain(gocGiaDinhBanDau, minAngles[ch], maxAngles[ch]);
    float gocDich   = mucTieu[ch];
    unsigned long tBatDau = millis();

    while (true) {
      unsigned long daTroi = millis() - tBatDau;
      if (daTroi >= THOI_GIAN_MOI_SERVO_MS) {
        servoAngles[ch] = gocDich;
        setServoAngle(ch, gocDich);
        break;
      }
      float tiLe = (float)daTroi / (float)THOI_GIAN_MOI_SERVO_MS;
      float goc = gocBatDau + (gocDich - gocBatDau) * tiLe;
      servoAngles[ch] = goc;
      setServoAngle(ch, goc);
      delay(20);
    }

    Serial.printf("-> [SETUP] SERVO %d da toi vi tri: %.1f°\n", ch, gocDich);
  }
}

// ====================================================================
// [CORE 0] TASK ĐỌC PS2 & ĐIỀU KHIỂN XE + 4 SERVO
// ====================================================================
void vTaskPS2(void *pvParameters) {
  bool nutSelectDaTha = true;  // CHỐNG LẶP CHO NÚT SELECT
  bool nutStartDaTha  = true;  // CHỐNG LẶP CHO NÚT START

  // Tạm dừng 1s cho tín hiệu PS2 ổn định khi vừa bật nguồn/reset
  vTaskDelay(pdMS_TO_TICKS(1000)); 

  while(1) {
    if (ps2x.read_gamepad(false, 0)) {

      // ====== 1. XỬ LÝ NÚT SELECT: DI CHUYỂN TUẦN TỰ 4 SERVO VỀ VỊ TRÍ THIẾT LẬP ======
      if (ps2x.Button(PSB_SELECT)) {
        if (nutSelectDaTha) {
          batDauTuanTuServo(gocMucTieuSelect);   // Bắt đầu chuỗi tuần tự (mỗi servo 1 giây)
          nutSelectDaTha = false;
        }
      } else {
        nutSelectDaTha = true;
      }

      // ====== 1b. XỬ LÝ NÚT START: DI CHUYỂN TUẦN TỰ 4 SERVO VỀ VỊ TRÍ SETUP BAN ĐẦU ======
      if (ps2x.Button(PSB_START)) {
        if (nutStartDaTha) {
          batDauTuanTuServo(gocMucTieuSetup);    // Quay về vị trí setup ban đầu, cũng tuần tự 1 giây/servo
          nutStartDaTha = false;
        }
      } else {
        nutStartDaTha = true;
      }

      // ====== 2. LÁI XE THỦ CÔNG ======
      if (ps2x.Button(PSB_PAD_UP)) {
        tocDoYeuCauTrai = TOC_DO_PS2; tocDoYeuCauPhai = TOC_DO_PS2;
      }
      else if (ps2x.Button(PSB_PAD_DOWN)) {
        tocDoYeuCauTrai = -TOC_DO_PS2; tocDoYeuCauPhai = -TOC_DO_PS2;
      }
      else if (ps2x.Button(PSB_PAD_LEFT)) {
        tocDoYeuCauTrai = -TOC_DO_PS2; tocDoYeuCauPhai = TOC_DO_PS2;
      }
      else if (ps2x.Button(PSB_PAD_RIGHT)) {
        tocDoYeuCauTrai = TOC_DO_PS2; tocDoYeuCauPhai = -TOC_DO_PS2;
      }
      else {
        int ly = ps2x.Analog(PSS_LY);
        int lx = ps2x.Analog(PSS_LX);
        
        int tienLui = map(ly, 0, 255,  TOC_DO_PS2, -TOC_DO_PS2);
        int reTrai  = map(lx, 0, 255, -TOC_DO_PS2,  TOC_DO_PS2);
        
        if (abs(tienLui) < 30) tienLui = 0; // Vùng chết cần gạt
        if (abs(reTrai)  < 30) reTrai  = 0;
        
        if (tienLui == 0 && reTrai == 0) {
          dungXe(); 
        } else {
          tocDoYeuCauTrai = tienLui - reTrai;
          tocDoYeuCauPhai = tienLui + reTrai;
        }
      }

      // ====== 3. ĐIỀU KHIỂN 4 SERVO THỦ CÔNG (bị khóa trong lúc đang chạy tuần tự SELECT) ======
      if (!dangChayTuanTuServo) {
        int rx = ps2x.Analog(PSS_RX);
        int ry = ps2x.Analog(PSS_RY);

        bool gatlSangPhai  = (rx > 185); 
        bool gatlSangTrai  = (rx < 70);  
        bool gatlLenTren   = (ry < 70);  
        bool gatlXuongDuoi = (ry > 185); 

        // ---- ĐÃ HOÁN ĐỔI NÚT THEO YÊU CẦU ----
        // Servo 0: Tăng = SQUARE (thay CIRCLE), Giảm = CIRCLE (thay CROSS)
        updateServoManual(0, ps2x.Button(PSB_SQUARE) || gatlSangTrai, ps2x.Button(PSB_CIRCLE) || gatlSangPhai);

        // Servo 1: Tăng = TRIANGLE (giữ nguyên), Giảm = CROSS (thay SQUARE)
        updateServoManual(1, ps2x.Button(PSB_TRIANGLE) || gatlLenTren, ps2x.Button(PSB_CROSS) || gatlXuongDuoi);

        // Servo 2: Nút L1 -> Giảm góc | Nút R1 -> Tăng góc
        updateServoManual(2, ps2x.Button(PSB_R1), ps2x.Button(PSB_L1));

        // Servo 3: Nút L2 -> Giảm góc | Nút R2 -> Tăng góc
        updateServoManual(3, ps2x.Button(PSB_R2), ps2x.Button(PSB_L2));
      }
    }

    // Cập nhật chuỗi tuần tự servo mỗi vòng lặp (kể cả khi đọc PS2 lỗi 1 nhịp),
    // để chuyển động luôn mượt và đúng thời gian 1 giây/servo.
    capNhatTuanTuServo();

    vTaskDelay(pdMS_TO_TICKS(20)); 
  }
}

// ==========================================
// [CORE 1] TASK LIÊN TỤC CẬP NHẬT PWM MOTOR
// ==========================================
void vTaskMotor(void *pvParameters) {
  while(1) {
    chayXe(tocDoYeuCauTrai, tocDoYeuCauPhai);
    vTaskDelay(pdMS_TO_TICKS(10)); 
  }
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("\n==================================");
  Serial.println("ESP32 BAT DAU KHOI DONG");
  Serial.println("==================================");

  // 1. Cấu hình Motor
  pinMode(ENA_1, OUTPUT);
  pinMode(IN1_1, OUTPUT);
  pinMode(IN2_1, OUTPUT);
  pinMode(ENB_1, OUTPUT);
  pinMode(IN3_1, OUTPUT);
  pinMode(IN4_1, OUTPUT);

  // 2. Dừng motor
  chayXe(0,0);

  // 3. Cấu hình I2C & PCA9685 Servo Driver
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // Đưa cả 4 Servo về góc khởi đầu -- di chuyển TUẦN TỰ, mỗi servo 1 giây (không nhảy tức thời)
  diChuyenTuanTuLucSetup(gocMucTieuSetup);

  // IN THÔNG BÁO GÓC KHỞI TẠO CỦA 4 SERVO KHI VỪA KHỞI ĐỘNG
  Serial.println("\n--- GÓC KHỞI TẠO CỦA 4 SERVO ---");
  for (int i = 0; i < 4; i++) {
    Serial.printf("-> SERVO %d: %.1f° (An toàn: %.1f° - %.1f°)\n", 
                  i, servoAngles[i], minAngles[i], maxAngles[i]);
  }
  Serial.println("----------------------------------\n");

  // 4. Khởi tạo PS2
  int error = ps2x.config_gamepad(PS2_CLK, PS2_CMD, PS2_SEL, PS2_DAT, true, true);
  Serial.print("Ma loi PS2 = ");
  Serial.println(error);

  // 5. Tạo các Task FreeRTOS
  xTaskCreatePinnedToCore(vTaskPS2, "Task_PS2", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(vTaskMotor, "Task_Motor", 2048, NULL, 1, NULL, 1);

  Serial.println("==================================");
  Serial.println("SETUP HOAN TAT!");
  Serial.println("==================================");
}

void loop() {
  vTaskDelete(NULL);
}
