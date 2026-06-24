// ============================================================
// CODE DO DIEN TRO ETEK - ESP32 + TFT ILI9341 - V12 FIXED VSUPPLY
// ------------------------------------------------------------
// Chuc nang:
// - Do dien tro thong qua dien ap roi tren R shunt
// - Hien thi gia tri len LCD TFT ILI9341
// - Bao ket qua OK / NG
// - Xuat DAC IO25
// - Dieu khien LED OK / NG
// - Chong nhieu ket qua
// - Giu ket qua hien thi 10 giay
// ============================================================

// Thu vien giao tiep SPI
#include <SPI.h>
// Thu vien do hoa co ban cho TFT
#include <Adafruit_GFX.h>
// Thu vien dieu khien LCD ILI9341
#include <Adafruit_ILI9341.h>
#include <math.h>

// Chan CS cua man hinh TFT
#define TFT_CS    5
// Chan RESET cua TFT
#define TFT_RST   4
// Chan Data/Command cua TFT
#define TFT_DC    13
#define TFT_MOSI  23
#define TFT_SCLK  18

#define LED_PIN    2
#define OK_OUT_PIN 14      // IO14 len 1 khi ket qua OK
#define NG_OUT_PIN 15      // IO15 len 1 khi ket qua NG
#define DAC_PIN    25
#define ADC_SHUNT  32
#define ADC_SUPPLY 33

Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST, -1);

// ===================== HIEU CHUAN PHAN CUNG =====================
const float R_SHUNT_OHM = 1800.0;
const float SHUNT_AMP_GAIN = 0.15;
const float SUPPLY_DIV_RATIO = 11.0;

float LED_VF_CAL = 2.55;   // Calibrated from real measurement

const float ADC32_OFFSET_V = 0.000;
const float ADC33_OFFSET_V = 0.000;

// V12: Vsupply chi duoc doc va luu lai 1 lan sau khi bat nguon.
// Tat ca cac phep tinh Rx ve sau se dung gia tri Vsupply da chot nay,
// khong loc nhieu va khong cap nhat lai theo tung chu ky do.
bool supplyLatched = false;
float fixedAdcSupplyV = 0.0f;   // Dien ap ADC33 da chot sau khi tru offset
float fixedVSupply = 0.0f;      // Vsupply thuc te da chot sau chia ap


// =====================================================
// Output control cache
// Chi cap nhat DAC/OK/NG khi trang thai thay doi
// =====================================================
bool lastOutputOK = false;
bool lastOutputNG = false;
uint8_t lastOutputDacCode = 255;

const float DAC_FULL_SCALE_V = 3.30;
const float DAC_OUTPUT_SCALE_10V = 10.00; // Log quy doi DAC IO25 tu 0-255 thanh 0-10V

const float R_MIN_OHM = 0.0;
const float R_MAX_OHM = 1000.0;
const float MIN_VALID_CURRENT_A = 0.0002;

// Neu Vshunt nho hon nguong nay thi hien thi O.L ohm
const float VSHUNT_ENABLE_THRESHOLD_V = 14.0;

// Nguong danh gia san pham OK/NG
const float R_OK_MIN_OHM = 310.0;
const float R_OK_MAX_OHM = 350.0;

// ===================== TIMER =====================
unsigned long previousLedMillis = 0;
const unsigned long ledInterval = 500;
bool ledState = LOW;

unsigned long previousAdcMillis = 0;
const unsigned long adcInterval = 5;         // Doc nhanh, cap nhat phep do lien tuc
const unsigned long displayInterval = 45;     // LCD cap nhat nhanh hon

// Ban V9: doc ADC32 va ADC33 theo cap gan nhu dong thoi, de Vsupply va Vshunt khong bi lech pha.
// Khong nen lay 500-1000 mau vi se tao tre; dung trimmed mean de nhanh ma van chong nhieu.
const int ADC_PAIR_SAMPLES = 40;              // V10: giam mau de doc nhanh hon
const int ADC_PAIR_TRIM = 5;                  // V10: bo 5 mau thap + 5 mau cao, loc nhieu nhung van nhanh
const uint16_t ADC_SAMPLE_DELAY_US = 1;       // V10: delay nho hon de tang toc doc

// Bo mau dau sau khi chuyen kenh ADC de giam anh huong bo lay mau/giu cua ESP32.
// Neu khong bo mau dau, ADC32 co the bi keo theo gia tri vua doc o ADC33 va nguoc lai.
const int ADC_DUMMY_READS = 3;

// Chong hien thi gia tri Rx ao luc moi cam tai / moi chuyen trang thai.
// Can co nhieu lan do hop le lien tiep moi cho phep cap nhat LCD, DAC, OK/NG.
const int VALID_CONFIRM_READS = 2;        // Giam tu 6 xuong 2 de tranh bi giu 0R qua lau
const float RX_ABSOLUTE_MAX_OHM = 3000.0;      // Noi rong, tranh cat nham gia tri luc moi on dinh      // Chan gia tri Rx qua lon do chia cho dong qua nho
const float RX_SPIKE_REJECT_OHM = 80.0;        // Gioi han toc do nhay lon cua Rx de tranh vot cao
const float VSHUNT_JUMP_REJECT_V = 100.0;        // Loai xung Vshunt bat thuong giua 2 chu ky
const float RAW_STABLE_VSHUNT_DELTA_V = 0.80;  // Noi rong dieu kien on dinh Vshunt  // Vshunt phai on dinh moi cap nhat Rx
const float RAW_STABLE_SUPPLY_DELTA_V = 0.80;  // Noi rong dieu kien on dinh Vsupply  // Vsupply phai on dinh moi cap nhat Rx
const int RAW_STABLE_CONFIRM_READS = 1;        // Chi can 1 lan on dinh, neu cao qua se bi 0R        // So lan lien tiep on dinh truoc khi chap nhan tinh Rx

// Doc ADC theo tung block roi loai block min/max de giam xung nhieu bat thuong.
// 1000 mau / 20 block = moi block 50 mau; bo block cao nhat va thap nhat.
const int ADC_ROBUST_BLOCKS = 8;

// Loc hien thi/dau ra cuoi de gia tri dien tro khong nhay lien tuc.
// RX_DISPLAY_DEADBAND_OHM: neu bien thien nho hon nguong nay thi giu nguyen gia tri cu.
// RX_DISPLAY_ALPHA: neu bien thien lon hon nguong thi bam theo tu tu, khong nhay tuc thoi.
const float RX_DISPLAY_DEADBAND_OHM = 0.50;  // V10: chan rung nho tren LCD/DAC, van giu thap phan
const float RX_DISPLAY_ALPHA = 1.00;          // V11: khong keo dan gia tri, nhan ngay gia tri da loc ADC
const float RX_DISPLAY_SNAP_OHM = 0.25;       // Gan dung thi snap ve ngay
const float RX_NEW_LOAD_SNAP_OHM = 20.0;      // Neu doi dien tro that >20R thi reset bo loc va cap nhat ngay
const float RX_VALID_MAX_FOR_DAC_OHM = 1200.0; // Chan ket qua bat thuong truoc khi dua ra DAC/LCD


// Loc EMA tach rieng: Vsupply can on dinh hon, Vshunt can phan hoi nhanh hon.
const float SUPPLY_FILTER_ALPHA = 1.00;      // V9 khong dung EMA cho Vsupply de tranh tre/le ch pha
const float SHUNT_FILTER_ALPHA  = 1.00;      // V9 khong dung EMA cho Vshunt
const float RX_FILTER_ALPHA     = 1.00;      // V9 gan Rx truc tiep sau trimmed mean
bool filterReady = false;
float f_adcSupplyV = 0, f_adcShuntV = 0;
float f_vSupply = 0, f_vShunt = 0, f_currentA = 0, f_rUnknown = 0, f_rDisplay = 0, f_dacVoltageSet = 0;
uint8_t f_dacCode = 0;
bool f_valid = false;
bool f_overLimit = true;
bool rxDisplayReady = false;
unsigned long previousDisplayMillis = 0;

int validMeasureCount = 0;
int rawStableCount = 0;
float lastRawVshunt = 0.0;
float lastRawSupply = 0.0;
bool lastRawReady = false;
float lastAcceptedRawVshunt = 0.0;
bool lastAcceptedRawVshuntReady = false;

char oldResistance[32] = "";
char oldResistancePadded[16] = "";
char oldResult[16] = "";
char oldSmallInfo[64] = "";

bool resultOK = false;
bool resultNG = false;
bool measuringActive = false;   // V11: dung de reset toan bo bien nho khi bat dau lan do moi

// ===================== LOC MEDIAN CHO RX =====================
// Median 5 mau giup loai xung nhieu le tren gia tri dien tro.
// Khi thay doi dien tro that su qua lon, reset bo median de gia tri moi len nhanh.
const int RX_MEDIAN_SIZE = 3;
float rxMedianBuf[RX_MEDIAN_SIZE];
int rxMedianCount = 0;
int rxMedianIndex = 0;


// ===================== GIU KET QUA SAU KHI DO =====================
// Khi dang do hop le: LCD cap nhat lien tuc gia tri moi nhat.
// Khi chuyen ve O.L: giu lai gia tri va OK/NG cuoi cung trong 10 giay.
const unsigned long RESULT_HOLD_TIME_MS = 3000;   // Giu LCD, DAC, OK/NG trong 3 giay sau khi mat gia tri do

// =====================================================
// Fixed Vsupply capture - non blocking timer method
// =====================================================
const int VSUPPLY_FIX_SAMPLE_COUNT = 500;
const unsigned long VSUPPLY_FIX_SAMPLE_INTERVAL_MS = 1;  // Moi 1ms lay 1 mau, 500 mau mat khoang 0.5 giay

bool fixedVSupplyCaptured = false;
int fixedVSupplySampleIndex = 0;
double fixedVSupplySum = 0.0;
unsigned long previousVSupplyFixMillis = 0;

bool holdResultAvailable = false;
unsigned long lastValidMeasureMillis = 0;
float holdResistanceValue = 0.0;
uint8_t holdDacCode = 0;
float holdDacVoltageSet = 0.0;
bool holdResultOK = false;
bool holdResultNG = false;

// ===================== CHONG NHIEU KET QUA OK/NG =====================
// Chi chap nhan OK/NG khi trang thai do on dinh lien tuc.
// Neu thao tac nhanh gay nhieu thoang qua thi se khong cap nhat LCD/LED.
const unsigned long RESULT_STABLE_TIME_MS = 100;  // Xac nhan OK/NG sau 100ms on dinh
const float RESULT_CHANGE_HYST_OHM = 8.0;         // Vung tre quanh nguong OK/NG

enum ResultState {
  RESULT_NONE = 0,
  RESULT_OK = 1,
  RESULT_NG = 2
};

ResultState candidateResult = RESULT_NONE;
ResultState confirmedResult = RESULT_NONE;
unsigned long candidateStartMillis = 0;
bool resultConfirmed = false;

// ===================== MAU SAC =====================
#define ETEK_BLUE   0x03AF
#define DARK_BLUE   0x0210
#define OK_GREEN    0x6E00
#define NG_RED      0xE800
#define LINE_GRAY   0x8410

// ===================== HAM DOC ADC =====================
// V9 - Doc IO32 va IO33 theo cap, sau do dung trimmed mean.
// Muc tieu: gia tri dung nhanh, khong bi tinh Rx tu Vsupply moi + Vshunt cu.
void sortFloatArray(float *a, int n) {
  for (int i = 1; i < n; i++) {
    float key = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > key) {
      a[j + 1] = a[j];
      j--;
    }
    a[j + 1] = key;
  }
}

float trimmedMeanMv(float *buf, int n, int trim) {
  if (n <= 0) return 0.0f;
  if (trim * 2 >= n) trim = 0;

  sortFloatArray(buf, n);

  double sum = 0.0;
  int count = 0;
  for (int i = trim; i < n - trim; i++) {
    sum += buf[i];
    count++;
  }
  if (count <= 0) return 0.0f;
  return (float)(sum / count);
}

void readAdcPairVoltage(float &adc32V, float &adc33V) {
  static float buf32[ADC_PAIR_SAMPLES];
  static float buf33[ADC_PAIR_SAMPLES];

  // Bo vai mau dau cua ca 2 kenh de giam anh huong ADC sample/hold.
  for (int d = 0; d < ADC_DUMMY_READS; d++) {
    analogReadMilliVolts(ADC_SHUNT);
    analogReadMilliVolts(ADC_SUPPLY);
  }

  for (int i = 0; i < ADC_PAIR_SAMPLES; i++) {
    // Doc theo cap: moi cap gom IO32 va IO33 sat nhau ve thoi gian.
    buf32[i] = (float)analogReadMilliVolts(ADC_SHUNT);
    buf33[i] = (float)analogReadMilliVolts(ADC_SUPPLY);
    delayMicroseconds(ADC_SAMPLE_DELAY_US);
  }

  float mv32 = trimmedMeanMv(buf32, ADC_PAIR_SAMPLES, ADC_PAIR_TRIM);
  float mv33 = trimmedMeanMv(buf33, ADC_PAIR_SAMPLES, ADC_PAIR_TRIM);

  adc32V = mv32 / 1000.0f;
  adc33V = mv33 / 1000.0f;
}

void latchSupplyVoltageOnce() {
  // Doc Vsupply 1 lan sau khi bat nguon va luu lai lam gia tri tham chieu co dinh.
  // Trong loop, ADC33 van co the duoc doc de debug, nhung khong dung de tinh Rx nua.
  float adc32DummyV = 0.0f;
  float adc33V = 0.0f;

  readAdcPairVoltage(adc32DummyV, adc33V);

  adc33V -= ADC33_OFFSET_V;
  if (adc33V < 0.0f) adc33V = 0.0f;

  fixedAdcSupplyV = adc33V;
  fixedVSupply = fixedAdcSupplyV * SUPPLY_DIV_RATIO;
  supplyLatched = true;

  Serial.print("FIXED VSUPPLY LATCHED: ADC33=");
  Serial.print(fixedAdcSupplyV, 4);
  Serial.print(" V, Vsupply=");
  Serial.print(fixedVSupply, 3);
  Serial.println(" V");
}

float smoothValueAlpha(float oldVal, float newVal, float alpha) {
  return oldVal + alpha * (newVal - oldVal);
}

float clampFloat(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

void resetRxMedian() {
  rxMedianCount = 0;
  rxMedianIndex = 0;
}

void prefillRxMedian(float value) {
  for (int i = 0; i < RX_MEDIAN_SIZE; i++) rxMedianBuf[i] = value;
  rxMedianCount = RX_MEDIAN_SIZE;
  rxMedianIndex = 0;
}

void resetMeasurementMemory() {
  // V11: Reset cac bien loc/bien nho de lan do moi khong bi keo theo gia tri cu.
  filterReady = false;
  rxDisplayReady = false;
  resetRxMedian();
  validMeasureCount = 0;
  rawStableCount = 0;
  lastRawReady = false;
  lastAcceptedRawVshuntReady = false;
  f_vSupply = 0.0f;
  f_vShunt = 0.0f;
  f_currentA = 0.0f;
  f_rUnknown = 0.0f;
  f_rDisplay = 0.0f;
  f_valid = false;
  f_overLimit = true;
}

float medianSmall(float *arr, int n) {
  float tmp[RX_MEDIAN_SIZE];
  for (int i = 0; i < n; i++) tmp[i] = arr[i];

  for (int i = 0; i < n - 1; i++) {
    for (int j = i + 1; j < n; j++) {
      if (tmp[j] < tmp[i]) {
        float t = tmp[i];
        tmp[i] = tmp[j];
        tmp[j] = t;
      }
    }
  }

  if (n <= 0) return 0.0;
  if (n % 2 == 1) return tmp[n / 2];
  return 0.5 * (tmp[n / 2 - 1] + tmp[n / 2]);
}

float updateRxMedian(float rxNew) {
  rxMedianBuf[rxMedianIndex] = rxNew;
  rxMedianIndex = (rxMedianIndex + 1) % RX_MEDIAN_SIZE;
  if (rxMedianCount < RX_MEDIAN_SIZE) rxMedianCount++;
  return medianSmall(rxMedianBuf, rxMedianCount);
}

float smoothValue(float oldVal, float newVal) {
  return smoothValueAlpha(oldVal, newVal, RX_FILTER_ALPHA);
}

// ===================== VE GIAO DIEN =====================
void drawCheckIcon(int cx, int cy, uint16_t bgColor) {
  tft.fillCircle(cx, cy, 22, ILI9341_BLACK);
  tft.drawCircle(cx, cy, 22, bgColor);
  tft.drawCircle(cx, cy, 21, bgColor);

  tft.drawLine(cx - 10, cy, cx - 3, cy + 8, bgColor);
  tft.drawLine(cx - 9, cy + 1, cx - 3, cy + 9, bgColor);
  tft.drawLine(cx - 3, cy + 8, cx + 13, cy - 12, bgColor);
  tft.drawLine(cx - 2, cy + 9, cx + 14, cy - 11, bgColor);
}

void drawResistorIcon(int cx, int cy) {
  tft.drawCircle(cx, cy, 27, ETEK_BLUE);
  tft.drawCircle(cx, cy, 26, ETEK_BLUE);

  tft.fillCircle(cx - 17, cy, 4, ETEK_BLUE);
  tft.fillCircle(cx + 17, cy, 4, ETEK_BLUE);
  tft.drawLine(cx - 17, cy, cx - 10, cy, ETEK_BLUE);
  tft.drawLine(cx + 10, cy, cx + 17, cy, ETEK_BLUE);

  int x0 = cx - 10;
  int y = cy;
  tft.drawLine(x0, y, x0 + 4, y - 5, ETEK_BLUE);
  tft.drawLine(x0 + 4, y - 5, x0 + 8, y + 5, ETEK_BLUE);
  tft.drawLine(x0 + 8, y + 5, x0 + 12, y - 5, ETEK_BLUE);
  tft.drawLine(x0 + 12, y - 5, x0 + 16, y + 5, ETEK_BLUE);
  tft.drawLine(x0 + 16, y + 5, x0 + 20, y, ETEK_BLUE);
}

// Ve giao dien co dinh tren man hinh TFT
void drawStaticScreen() {
  tft.fillScreen(ILI9341_BLACK);

  // Header
  tft.fillRoundRect(10, 8, 300, 42, 3, DARK_BLUE);
  tft.drawFastHLine(28, 28, 55, ILI9341_WHITE);
  tft.drawFastHLine(237, 28, 55, ILI9341_WHITE);

  tft.setTextColor(ILI9341_WHITE, DARK_BLUE);
  tft.setTextSize(4);
  tft.setCursor(112, 14);   // Can giua chu ETEK trong header
  tft.print("ETEK");

  // Left icon area
  drawResistorIcon(54, 92);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setTextSize(1);
  tft.setCursor(25, 127);
  tft.print("RESISTANCE");
  tft.setCursor(38, 139);
  tft.print("VALUE");

  tft.drawFastVLine(92, 60, 86, LINE_GRAY);

  // Resistance value box
  tft.drawRoundRect(105, 62, 205, 70, 10, ETEK_BLUE);
  tft.drawRoundRect(106, 63, 203, 68, 10, ETEK_BLUE);

  // Result title and box
  tft.drawFastHLine(10, 147, 300, LINE_GRAY);
  tft.setTextColor(ILI9341_WHITE, ILI9341_BLACK);
  tft.setTextSize(2);
  tft.setCursor(124, 153);
  tft.print("RESULT");

  tft.drawRoundRect(58, 178, 204, 45, 7, OK_GREEN);

  // Footer
  tft.fillRect(10, 226, 300, 14, DARK_BLUE);
  tft.setTextColor(ILI9341_WHITE, DARK_BLUE);
  tft.setTextSize(1);
  tft.setCursor(53, 230);
  String slogan = "QUALITY FIRST - CUSTOMER FIRST";
int16_t x1, y1;
uint16_t w, h;
tft.setTextSize(1);
tft.getTextBounds(slogan, 0, 0, &x1, &y1, &w, &h);
int centerX = (320 - w) / 2;
tft.setCursor(centerX, 231);   // Fine tuning vị trí slogan trên nền xanh
tft.print(slogan);
}

// Hien thi gia tri dien tro va chi cap nhat ky tu thay doi
void drawResistanceValue(const char *txt, uint16_t color) {
  // Ve theo tung ky tu va CAN GIUA trong o hien thi
  // Ky tu nao thay doi thi moi ve lai ky tu do.

  char padded[16];
  snprintf(padded, sizeof(padded), "%s", txt);

  if (strcmp(padded, oldResistancePadded) == 0) return;

  // Xac dinh size font theo do dai
  int textSize;
  if (strlen(padded) <= 4) {
    textSize = 5;   // O.L
  } else if (strlen(padded) <= 7) {
    textSize = 5;   // 320.0R
  } else if (strlen(padded) <= 9) {
    textSize = 4;
  } else {
    textSize = 3;
  }

  int charW = 6 * textSize;
  int charH = 8 * textSize;

  int textW = strlen(padded) * charW;

  // O gia tri: x=105..310, y=62..132
  const int boxX = 105;
  const int boxY = 62;
  const int boxW = 205;
  const int boxH = 70;

  // Tinh toa do can giua
  int startX = boxX + (boxW - textW) / 2;
  int startY = boxY + (boxH - charH) / 2;

  // Neu do dai thay doi -> xoa full box 1 lan
  if (strlen(oldResistancePadded) != strlen(padded)) {
    tft.fillRect(112, 72, 190, 48, ILI9341_BLACK);
    memset(oldResistancePadded, 0, sizeof(oldResistancePadded));
  }

  tft.setTextSize(textSize);
  tft.setTextColor(color, ILI9341_BLACK);

  // Neu toa do thay doi -> clear full vung
  static int oldStartX = -1;
  static int oldTextSize = -1;

  if (oldStartX != startX || oldTextSize != textSize) {
    tft.fillRect(112, 72, 190, 48, ILI9341_BLACK);
    memset(oldResistancePadded, 0, sizeof(oldResistancePadded));
  }

  // Chi update ky tu thay doi
  for (int i = 0; i < strlen(padded); i++) {
    if (padded[i] != oldResistancePadded[i]) {

      int x = startX + i * charW;

      tft.fillRect(x, startY, charW, charH, ILI9341_BLACK);

      tft.setCursor(x, startY);

      char c[2];
      c[0] = padded[i];
      c[1] = '\0';

      tft.print(c);
    }
  }

  strncpy(oldResistancePadded, padded, sizeof(oldResistancePadded) - 1);
  oldResistancePadded[sizeof(oldResistancePadded) - 1] = '\0';

  oldStartX = startX;
  oldTextSize = textSize;
}

// Ve khung ket qua OK / NG
void drawResultBox(const char *resultText, uint16_t color, bool isOK) {
  if (strcmp(resultText, oldResult) == 0) return;

  // RESULT box: x=60, y=180, w=200, h=41
  const int boxX = 60;
  const int boxY = 180;
  const int boxW = 200;
  const int boxH = 41;

  tft.fillRoundRect(boxX, boxY, boxW, boxH, 7, color);
  tft.drawRoundRect(boxX - 2, boxY - 2, boxW + 4, boxH + 4, 7, color);
  tft.drawRoundRect(boxX - 1, boxY - 1, boxW + 2, boxH + 2, 7, color);

  // Can giua ca cum icon + chu trong o RESULT
  // Font size 4: moi ky tu rong ~24px, cao ~32px
  const int textSize = 4;
  const int iconR = 18;
  const int iconD = iconR * 2;
  const int gap = 18;
  const int textW = 2 * 6 * textSize;    // OK/NG co 2 ky tu
  const int groupW = iconD + gap + textW;

  const int groupX = boxX + (boxW - groupW) / 2;
  const int iconCx = groupX + iconR;
  const int iconCy = boxY + boxH / 2;
  const int textX = groupX + iconD + gap;
  const int textY = boxY + 5;

  tft.setTextSize(textSize);

  if (isOK) {
    // OK: nen xanh, icon tron trang, dau tich xanh, chu OK trang
    tft.fillCircle(iconCx, iconCy, iconR, ILI9341_WHITE);

    // Dau tich day hon
    for (int i = -2; i <= 2; i++) {
      tft.drawLine(iconCx - 9, iconCy + i,     iconCx - 2, iconCy + 7 + i, color);
      tft.drawLine(iconCx - 2, iconCy + 7 + i, iconCx + 12, iconCy - 10 + i, color);
    }

    tft.setTextColor(ILI9341_WHITE, color);
    tft.setCursor(textX, textY);
    tft.print("OK");
  } else {
    // NG: nen do, icon tron trang, dau X do, chu NG trang
    tft.fillCircle(iconCx, iconCy, iconR, ILI9341_WHITE);

    // Dau X day hon
    for (int i = -2; i <= 2; i++) {
      tft.drawLine(iconCx - 9, iconCy - 9 + i, iconCx + 9, iconCy + 9 + i, color);
      tft.drawLine(iconCx - 9, iconCy + 9 + i, iconCx + 9, iconCy - 9 + i, color);
    }

    tft.setTextColor(ILI9341_WHITE, color);
    tft.setCursor(textX, textY);
    tft.print("NG");
  }

  strncpy(oldResult, resultText, 15);
  oldResult[15] = '\0';
}

void drawSmallInfo(float vs, float vsh, float currentmA) {
  // Da bo dong hien thi I: ... Vsh... theo yeu cau
}


void clearResultBox() {
  // Xoa noi dung OK/NG khi dang O.L hoac chua co gia tri do hop le
  if (strcmp(oldResult, "BLANK") == 0) return;

  const int boxX = 60;
  const int boxY = 180;
  const int boxW = 200;
  const int boxH = 41;

  tft.fillRoundRect(boxX, boxY, boxW, boxH, 7, ILI9341_BLACK);
  tft.drawRoundRect(boxX - 2, boxY - 2, boxW + 4, boxH + 4, 7, LINE_GRAY);
  tft.drawRoundRect(boxX - 1, boxY - 1, boxW + 2, boxH + 2, 7, LINE_GRAY);

  strncpy(oldResult, "BLANK", 15);
  oldResult[15] = '\0';
}

// ===================== SETUP =====================
// ===================== HAM SETUP =====================
// Chay 1 lan duy nhat khi ESP32 khoi dong
void setup() {
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  pinMode(OK_OUT_PIN, OUTPUT);
  pinMode(NG_OUT_PIN, OUTPUT);
  digitalWrite(OK_OUT_PIN, LOW);
  digitalWrite(NG_OUT_PIN, LOW);
  pinMode(DAC_PIN, OUTPUT);

  analogReadResolution(12);
  analogSetPinAttenuation(ADC_SHUNT, ADC_11db);
  analogSetPinAttenuation(ADC_SUPPLY, ADC_11db);

  // V21: Khong dung delay de chot Vsupply trong setup.
  // Vsupply se duoc lay trung binh 500 mau bang timer trong loop.

  dacWrite(DAC_PIN, 0);

  tft.begin();
  tft.setRotation(3);
  drawStaticScreen();
}

// ===================== LOOP =====================
// ===================== HAM LOOP =====================
// Chay lap lien tuc

void updateFixedVSupplyCapture(unsigned long now) {

  if (fixedVSupplyCaptured) {
    return;
  }

  // Lay moi mau theo timer, khong dung delay.
  if (now - previousVSupplyFixMillis < VSUPPLY_FIX_SAMPLE_INTERVAL_MS) {
    return;
  }

  previousVSupplyFixMillis = now;

  // Doc rieng ADC33 de chot Vsupply.
  // analogReadMilliVolts tra ve don vi mV da theo attenuation cua ESP32.
  float adc33V = (float)analogReadMilliVolts(ADC_SUPPLY) / 1000.0f;

  adc33V -= ADC33_OFFSET_V;
  if (adc33V < 0.0f) {
    adc33V = 0.0f;
  }

  fixedVSupplySum += adc33V;
  fixedVSupplySampleIndex++;

  if (fixedVSupplySampleIndex >= VSUPPLY_FIX_SAMPLE_COUNT) {

    fixedAdcSupplyV = (float)(fixedVSupplySum / VSUPPLY_FIX_SAMPLE_COUNT);

    // Mach dang dung cau chia ap, nen Vsupply thuc te = dien ap ADC33 * ti le chia ap.
    fixedVSupply = fixedAdcSupplyV * SUPPLY_DIV_RATIO;

    fixedVSupplyCaptured = true;
    supplyLatched = true;

    Serial.print("FIXED_VSUPPLY_CAPTURED: ADC33_AVG=");
    Serial.print(fixedAdcSupplyV, 4);
    Serial.print(" V, Vsupply=");
    Serial.print(fixedVSupply, 3);
    Serial.println(" V");
  }
}

void loop() {


  unsigned long now = millis();

  updateFixedVSupplyCapture(now);

  if (!fixedVSupplyCaptured) {
    // Dang chot Vsupply bang 500 mau ADC33, khong cho phep tinh Rx khi chua co Vsupply_fix.
    digitalWrite(OK_OUT_PIN, LOW);
    digitalWrite(NG_OUT_PIN, LOW);
    dacWrite(DAC_PIN, 0);
    return;
  }

  if (now - previousLedMillis >= ledInterval) {
    previousLedMillis = now;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }

  if (now - previousAdcMillis >= adcInterval) {
    previousAdcMillis = now;

    float adc32V = 0.0f;
    float adc33V = 0.0f;
    readAdcPairVoltage(adc32V, adc33V);

    adc32V -= ADC32_OFFSET_V;
    adc33V -= ADC33_OFFSET_V;
    if (adc32V < 0) adc32V = 0;
    if (adc33V < 0) adc33V = 0;

    // V12: ADC32 van doc lien tuc de tinh Vshunt.
    // ADC33 chi dung de debug; phep tinh Rx dung Vsupply da chot luc bat nguon.
    f_adcShuntV = adc32V;
    f_adcSupplyV = fixedAdcSupplyV;

    // Phong truong hop setup chua chot duoc Vsupply. Binh thuong nhanh nay khong chay.
    if (!supplyLatched) {
      fixedAdcSupplyV = adc33V;
      fixedVSupply = fixedAdcSupplyV * SUPPLY_DIV_RATIO;
      supplyLatched = true;
    }

    double vSupplyD = (double)fixedVSupply;
    double vShuntD  = (double)adc32V / (double)SHUNT_AMP_GAIN;
    float vSupply = (float)vSupplyD;
    float vShunt  = (float)vShuntD;

    // Kiem tra do on dinh raw sau khi da loc ADC.
    // V12: Vsupply da co dinh, nen dieu kien on dinh chu yeu phu thuoc Vshunt.
    bool rawStable = false;
    if (!lastRawReady) {
      lastRawVshunt = vShunt;
      lastRawSupply = vSupply;
      lastRawReady = true;
      rawStableCount = 0;
    } else {
      float dVsh = fabs(vShunt - lastRawVshunt);
      float dVs  = fabs(vSupply - lastRawSupply);

      if (dVsh <= RAW_STABLE_VSHUNT_DELTA_V && dVs <= RAW_STABLE_SUPPLY_DELTA_V) {
        rawStableCount++;
        if (rawStableCount > RAW_STABLE_CONFIRM_READS) rawStableCount = RAW_STABLE_CONFIRM_READS;
      } else {
        rawStableCount = 0;
      }

      lastRawVshunt = vShunt;
      lastRawSupply = vSupply;
    }
    rawStable = (rawStableCount >= RAW_STABLE_CONFIRM_READS);

    double currentAD = (double)vShunt / (double)R_SHUNT_OHM;

    double vLedAndRxD = (double)vSupply - (double)vShunt;
    double vRxD = vLedAndRxD - (double)LED_VF_CAL;

    float currentA = (float)currentAD;
    float vRx = (float)vRxD;
    float rUnknown = 0.0;
    bool valid = false;
    bool overLimit = false;

    if (vShunt < VSHUNT_ENABLE_THRESHOLD_V) {
      overLimit = true;
      valid = false;
      rUnknown = 0.0;
    } else {
      overLimit = false;

      if (currentA < MIN_VALID_CURRENT_A || vSupply < 1.0) {
        valid = false;
        rUnknown = 0.0;
      } else {
        // Khong khoa phep tinh Rx chi vi rawStable chua du.
        // Ban cu truoc dat valid=false khi rawStable=false nen LCD/DAC de bi ve 0R.
        // rawStable chi dung de danh dau do tin cay, con Rx van duoc tinh de bam nhanh gia tri that.
        valid = true;
        if (vRx < 0.0) vRx = 0.0;
        double rCalcD = vRxD / currentAD;
        if (!isfinite(rCalcD) || rCalcD < 0.0 || rCalcD > RX_VALID_MAX_FOR_DAC_OHM) {
          valid = false;
          rUnknown = 0.0;
        } else {
          rUnknown = (float)rCalcD;
        }
      }
    }

    // =====================================================
    // Loc logic de tranh Rx vot lon luc moi bat dau do
    // Nguyen nhan: Rx = Vrx / I, neu I dang nho hoac ADC chua on dinh
    // trong vai chu ky dau thi Rx se nhay len rat lon.
    // =====================================================
    if (valid) {
      // Loai gia tri phi thuc te do xung ADC/dong qua nho.
      if (rUnknown > RX_ABSOLUTE_MAX_OHM) {
        valid = false;
        rUnknown = 0.0;
      }

      // Loai xung Vshunt bat thuong giua 2 lan doc lien tiep.
      // Khi thao tac binh thuong Vshunt khong nen nhay qua manh trong 1 chu ky.
      if (valid && lastAcceptedRawVshuntReady && fabs(vShunt - lastAcceptedRawVshunt) > VSHUNT_JUMP_REJECT_V) {
        valid = false;
        rUnknown = 0.0;
      }
    }

    // V11: Xu ly bo loc Rx khong de bien nho cu lam vot gia tri.
    // Khi vua bat dau do hoac thay doi dien tro that, nap truc tiep gia tri moi vao median buffer.
    if (!valid) {
      resetRxMedian();
      measuringActive = false;
    } else {
      if (!measuringActive || !rxDisplayReady || fabs(rUnknown - f_rDisplay) > RX_NEW_LOAD_SNAP_OHM) {
        prefillRxMedian(rUnknown);
        measuringActive = true;
      }
      rUnknown = updateRxMedian(rUnknown);
    }

    if (valid) {
      validMeasureCount++;
      if (validMeasureCount > VALID_CONFIRM_READS) validMeasureCount = VALID_CONFIRM_READS;
    } else {
      validMeasureCount = 0;
    }

    // Cho LCD/Rx cap nhat ngay khi phep do hop le.
    // VALID_CONFIRM_READS chi nen dung cho OK/NG/DAC neu can, khong dung de ep gia tri do ve 0R.
    bool validStable = valid;

    if (!filterReady) {
      filterReady = true;
      f_vSupply = vSupply;
      f_vShunt = vShunt;
      f_currentA = currentA;
      f_valid = validStable;
      f_overLimit = overLimit;
      f_rUnknown = validStable ? rUnknown : 0.0;
      if (validStable) {
        lastAcceptedRawVshunt = vShunt;
        lastAcceptedRawVshuntReady = true;
      }
    } else {
      // vSupply/vShunt da duoc loc o muc ADC, nen khong loc lai lan nua de tranh tre qua nhieu.
      f_vSupply = vSupply;
      f_vShunt = vShunt;
      f_currentA = currentA;
      f_valid = validStable;
      f_overLimit = overLimit;

      if (overLimit || !validStable) {
        f_rUnknown = 0.0;
      } else {
        // Neu vua moi co gia tri hop le sau O.L thi nap truc tiep gia tri dau tien
        // thay vi loc tu 0 len, de LCD len nhanh nhung khong bi spike.
        // V9: nhan truc tiep gia tri Rx sau trimmed mean, khong gioi han toc do va khong EMA.
        // Neu gioi han toc do/EMA, gia tri se phai giam dan moi ve dung.
        f_rUnknown = rUnknown;

        lastAcceptedRawVshunt = vShunt;
        lastAcceptedRawVshuntReady = true;
      }
    }

    // =====================================================
    // Loc lop cuoi cho gia tri dien tro dua len LCD va DAC.
    // Muc dich: phep tinh noi bo van bam nhanh, nhung gia tri hien thi/dau ra
    // chi thay doi khi Rx that su doi > ~1.2 ohm.
    // =====================================================
    if (f_valid && !f_overLimit) {
      if (!rxDisplayReady) {
        f_rDisplay = f_rUnknown;
        rxDisplayReady = true;
      } else {
        float dDisplay = f_rUnknown - f_rDisplay;
        // V11: Khong dung EMA keo dan nua de tranh hien tuong gia tri cao roi giam dan.
        // Nhieu nho thi giu, thay doi that thi gan ngay.
        if (fabs(dDisplay) > RX_DISPLAY_DEADBAND_OHM) {
          f_rDisplay = f_rUnknown;
        }
        if (fabs(f_rUnknown - f_rDisplay) < RX_DISPLAY_SNAP_OHM) {
          f_rDisplay = f_rUnknown;
        }
      }
    } else {
      f_rDisplay = 0.0;
      rxDisplayReady = false;
      measuringActive = false;
    }

    // Tinh DAC theo gia tri da loc hien thi, khong lay truc tiep Rx tho de DAC bot rung.
    float rForDac = (f_valid && !f_overLimit) ? clampFloat(f_rDisplay, R_MIN_OHM, R_MAX_OHM) : 0.0;
    f_dacCode = (uint8_t)round((rForDac - R_MIN_OHM) * 255.0 / (R_MAX_OHM - R_MIN_OHM));
    f_dacVoltageSet = (f_dacCode / 255.0) * DAC_FULL_SCALE_V;

    // =====================================================
    // Xac nhan ket qua OK / NG de chong nhieu
    // Chi khi ket qua on dinh lien tuc RESULT_STABLE_TIME_MS
    // thi moi cho hien thi va bat LED.
    // =====================================================

    ResultState instantResult = RESULT_NONE;

    if (!f_overLimit && f_valid) {
      // Co vung tre de tranh nhay lien tuc sat nguong
      if (f_rDisplay >= R_OK_MIN_OHM && f_rDisplay <= R_OK_MAX_OHM) {
        instantResult = RESULT_OK;
      } else if (f_rDisplay < (R_OK_MIN_OHM - RESULT_CHANGE_HYST_OHM) ||
                 f_rDisplay > (R_OK_MAX_OHM + RESULT_CHANGE_HYST_OHM)) {
        instantResult = RESULT_NG;
      } else {
        // Nam trong vung tre gan bien -> giu ket qua cu, khong xac nhan moi
        instantResult = confirmedResult;
      }
    } else {
      instantResult = RESULT_NONE;
    }

    if (instantResult != candidateResult) {
      candidateResult = instantResult;
      candidateStartMillis = now;
    }

    resultConfirmed = false;

    if (candidateResult != RESULT_NONE &&
        (now - candidateStartMillis >= RESULT_STABLE_TIME_MS)) {
      confirmedResult = candidateResult;
      resultConfirmed = true;
    }

    if (instantResult == RESULT_NONE) {
      candidateResult = RESULT_NONE;
      confirmedResult = RESULT_NONE;
      resultConfirmed = false;
    }

    if (!f_valid || f_overLimit) {
      // V11: Khi mat tai/O.L thi reset toan bo bien loc do,
      // tranh lan do tiep theo bi keo theo gia tri cu va bi vot.
      resetMeasurementMemory();
    }

    resultOK = (confirmedResult == RESULT_OK && resultConfirmed);
    resultNG = (confirmedResult == RESULT_NG && resultConfirmed);

    // LED OK/NG va DAC chi duoc xuat sau khi ket qua da xac nhan OK hoac NG.
    // Trong luc dang do/cho xac nhan thi tat OK/NG va DAC = 0.

    // Cap nhat bo nho gia tri do cuoi cung cho LCD
    // Chi luu khi OK/NG da duoc xac nhan on dinh de tranh luu nhieu thoang qua.
    if (!f_overLimit && f_valid && resultConfirmed) {
      lastValidMeasureMillis = now;
      holdResultAvailable = true;
      holdResistanceValue = f_rDisplay;
      holdDacCode = f_dacCode;
      holdDacVoltageSet = f_dacVoltageSet;
      holdResultOK = resultOK;
      holdResultNG = resultNG;
    }

    // Khi khong con do hop le, LCD/DAC/OK/NG giu gia tri cuoi trong 2 giay.
    bool showHoldResult = false;
    if ((f_overLimit || !f_valid) && holdResultAvailable) {
      if (now - lastValidMeasureMillis <= RESULT_HOLD_TIME_MS) {
        showHoldResult = true;
      } else {
        holdResultAvailable = false;
      }
    }

    // =====================================================
    // Dong bo LED OK/NG va DAC theo trang thai dang hien tren LCD
    // - Neu LCD dang HOLD: LED va DAC giu theo ket qua cuoi.
    // - Neu dang do hop le: LED va DAC theo ket qua da xac nhan.
    // - Neu O.L/khong hop le: LED OFF, DAC = 0.
    // =====================================================
    bool outputOK = false;
    bool outputNG = false;
    uint8_t outputDacCode = 0;

    if (showHoldResult) {
      // Dang giu ket qua da xac nhan truoc do.
      outputOK = holdResultOK;
      outputNG = holdResultNG;
      outputDacCode = holdDacCode;

    } else if (!f_overLimit && f_valid && resultConfirmed && (resultOK || resultNG)) {
      // Chi xuat DAC va LED sau khi da xac nhan duoc ket qua OK hoac NG.
      // Trong thoi gian dang do/cho on dinh RESULT_STABLE_TIME_MS thi DAC = 0, OK/NG OFF.
      outputOK = resultOK;
      outputNG = resultNG;
      outputDacCode = f_dacCode;

    } else {
      outputOK = false;
      outputNG = false;
      outputDacCode = 0;
    }

    // Khong bao gio bat 2 LED cung luc.
    // V23: chi ghi ra chan OK/NG va DAC khi trang thai thay doi,
    // khong ghi lap lai lien tuc trong moi vong loop.
    if (outputOK != lastOutputOK || outputNG != lastOutputNG) {
      if (outputOK) {
        digitalWrite(OK_OUT_PIN, HIGH);
        digitalWrite(NG_OUT_PIN, LOW);
      } else if (outputNG) {
        digitalWrite(OK_OUT_PIN, LOW);
        digitalWrite(NG_OUT_PIN, HIGH);
      } else {
        digitalWrite(OK_OUT_PIN, LOW);
        digitalWrite(NG_OUT_PIN, LOW);
      }

      lastOutputOK = outputOK;
      lastOutputNG = outputNG;
    }

    if (outputDacCode != lastOutputDacCode) {
      dacWrite(DAC_PIN, outputDacCode);
      lastOutputDacCode = outputDacCode;
    }

    f_dacCode = outputDacCode;
    f_dacVoltageSet = (f_dacCode / 255.0) * DAC_FULL_SCALE_V;

    if (now - previousDisplayMillis >= displayInterval) {
      previousDisplayMillis = now;

      char rBuf[32];

      if (showHoldResult) {
        // Dang O.L/chua hop le nhung van giu ket qua cuoi 1 giay de nguoi dung xem lai
        if (holdResistanceValue >= 1000.0) {
          snprintf(rBuf, sizeof(rBuf), "%.3fk", holdResistanceValue / 1000.0);
        } else {
          snprintf(rBuf, sizeof(rBuf), "%.1fR", holdResistanceValue);
        }

        drawResistanceValue(rBuf, ILI9341_WHITE);

        if (holdResultOK) {
          drawResultBox("OK", OK_GREEN, true);
        } else if (holdResultNG) {
          drawResultBox("NG", NG_RED, false);
        } else {
          clearResultBox();
        }

      } else if (f_overLimit) {
        // Het thoi gian giu ket qua thi moi hien O.L
        snprintf(rBuf, sizeof(rBuf), "O.L");
        drawResistanceValue(rBuf, ILI9341_WHITE);
        clearResultBox();   // O.L thi khong hien OK hoac NG

      } else if (f_valid) {
        // Dang do hop le: cap nhat ngay gia tri moi nhat len LCD
        if (f_rDisplay >= 1000.0) {
          snprintf(rBuf, sizeof(rBuf), "%.3fk", f_rDisplay / 1000.0);
        } else {
          snprintf(rBuf, sizeof(rBuf), "%.1fR", f_rDisplay);
        }

        drawResistanceValue(rBuf, ILI9341_WHITE);

        if (resultOK) {
          drawResultBox("OK", OK_GREEN, true);
        } else if (resultNG) {
          drawResultBox("NG", NG_RED, false);
        } else {
          clearResultBox();  // Dang cho xac nhan on dinh, khong hien OK/NG
        }

      } else {
        // Khong hop le va khong co ket qua cuoi de giu
        snprintf(rBuf, sizeof(rBuf), "0.0R");
        drawResistanceValue(rBuf, ILI9341_WHITE);
        clearResultBox();
      }
}

    Serial.print("ADC32="); Serial.print(adc32V, 4);
    Serial.print(" V, ADC33_NOW="); Serial.print(adc33V, 4);
    Serial.print(" V, ADC33_FIXED="); Serial.print(fixedAdcSupplyV, 4);
    Serial.print(" V, Vsupply_FIXED="); Serial.print(vSupply, 3);
    Serial.print(" V, Vshunt="); Serial.print(vShunt, 3);
    Serial.print(" V, I="); Serial.print(currentA * 1000.0, 3);
    Serial.print(" mA, Vrx="); Serial.print(vRx, 3);
    Serial.print(" V, Rx=");
    if (overLimit) Serial.print("O.L");
    else if (valid) Serial.print(rUnknown, 2);
    else Serial.print("0.0");
    float dacLog10V = (f_dacCode / 255.0) * DAC_OUTPUT_SCALE_10V;
    Serial.print(" ohm, RxDisp="); Serial.print(f_rDisplay, 2);
    Serial.print(" ohm, DAC_OUT="); Serial.print(dacLog10V, 2);
    Serial.print(" V");
    Serial.print(", DAC_CODE="); Serial.print(f_dacCode);
    Serial.print(", OK_LED="); Serial.print(outputOK ? "ON" : "OFF");
    Serial.print(", NG_LED="); Serial.print(outputNG ? "ON" : "OFF");
    Serial.print(", VALID_COUNT="); Serial.print(validMeasureCount);
    Serial.print(", RAW_STABLE_COUNT="); Serial.print(rawStableCount);
    Serial.print(", LCD_HOLD="); Serial.print(showHoldResult ? "ON" : "OFF");
    Serial.print(", DAC_HOLD="); Serial.print(showHoldResult ? "ON" : "OFF");
    Serial.print(", INSTANT_RESULT=");
    if (instantResult == RESULT_OK) Serial.print("OK");
    else if (instantResult == RESULT_NG) Serial.print("NG");
    else Serial.print("NONE");
    Serial.print(", CONFIRMED_RESULT=");
    if (confirmedResult == RESULT_OK && resultConfirmed) Serial.println("OK");
    else if (confirmedResult == RESULT_NG && resultConfirmed) Serial.println("NG");
    else Serial.println("WAIT");
  }
}


/*
========================================================
Version : v13
Modified: 2026-05-18 11:37:59
Changes :
- Reduced RESULT_STABLE_TIME_MS from 1000ms to 300ms
- Faster resistance stabilization and OK/NG response
========================================================
*/


/*
========================================================
Version : v14
Modified: 2026-05-18 11:44:40
Changes :
- Reduced RESULT_STABLE_TIME_MS from 300ms to 150ms
- Centered slogan "QUALITY FIRST - CUSTOMER FIRST"
- Improved TFT text alignment
========================================================
*/


/*
========================================================
Version : v15
Modified: 2026-05-18 11:50:52
Changes :
- Kept slogan "QUALITY FIRST - CUSTOMER FIRST" centered horizontally
- Adjusted slogan Y position from 220 to 232 to avoid text moving upward
- RESULT_STABLE_TIME_MS remains 150ms
========================================================
*/


/*
========================================================
Version : v16
Modified: 2026-05-18 11:54:20
Changes :
- Fine tuned slogan vertical position
- Changed:
    tft.setCursor(centerX, 232);
  to:
    tft.setCursor(centerX, 231);
- Better alignment with blue background area
========================================================
*/


/*
========================================================
Version : v17
Modified: 2026-05-18 12:04:51
Changes :
- Reduced RESULT_HOLD_TIME_MS from 10000ms to 1000ms
- LCD holds the last stable resistance value for 2 seconds
- DAC output holds the last measured value for 2 seconds
- OK_OUT_PIN and NG_OUT_PIN hold the confirmed OK/NG status for 2 seconds
- After hold timeout: LCD returns to O.L/invalid state, DAC = 0, OK/NG outputs OFF
========================================================
*/


/*
========================================================
Version : v18
Modified: 2026-05-18 12:05:37
Changes :
- Increased RESULT_HOLD_TIME_MS from 1000ms to 2000ms
- LCD hold time increased to 2 seconds
- DAC output hold time increased to 2 seconds
- OK/NG output hold time increased to 2 seconds
========================================================
*/


/*
========================================================
Version : v19
Modified: 2026-05-18 12:14:08
Changes :
- Added 500-sample averaging before storing fixedVSupply
- ADC33 is sampled 500 times at startup
- Averaged Vsupply value is stored into fixedVSupply
- Reduced Vsupply noise before resistance calculations
========================================================
*/


/*
========================================================
Version : v20
Modified: 2026-05-18 12:17:01
Changes :
- Fixed compile errors from v19
- Replaced undefined names with existing code names:
    ADC_SUPPLY
    SUPPLY_DIV_RATIO
- Removed blocking delayMicroseconds method
- Added timer-based non-blocking 500-sample averaging for fixedVSupply
- Measurement starts only after fixedVSupply has been captured
========================================================
*/


/*
========================================================
Version : v21
Modified: 2026-05-18 12:19:49
Changes :
- Fixed compile error: removed call to undefined readAdcVoltageRobust()
- Fixed Vsupply calculation:
    fixedVSupply = fixedAdcSupplyV * SUPPLY_DIV_RATIO
- Removed blocking delay(300) and latchSupplyVoltageOnce() from setup
- Vsupply_fix is captured in loop by timer, 1 sample every 1ms
- ADC33 is averaged over 500 samples before saving fixedVSupply
- Measurement is blocked until fixedVSupply capture is completed
========================================================
*/


/*
========================================================
Version : v22
Modified: 2026-05-18 12:27:04
Changes :
- Reduced OK/NG confirmation time
- RESULT_STABLE_TIME_MS changed from 150ms to 100ms
- Faster OK/NG decision after resistance value becomes stable
- RESULT_HOLD_TIME_MS remains 2000ms
========================================================
*/


/*
========================================================
Version : v23
Modified: 2026-05-18 12:34:15
Changes :
- DAC OUT, OK LED, NG LED are no longer output during measurement/waiting time
- Outputs are enabled only after resultConfirmed = true and result is OK or NG
- During measurement or unstable state: DAC = 0, OK_OUT_PIN = LOW, NG_OUT_PIN = LOW
- DAC/OK/NG physical pins are updated only when output state changes, not repeatedly every loop
- RESULT_STABLE_TIME_MS remains 100ms
- RESULT_HOLD_TIME_MS remains 2000ms
========================================================
*/


/*
========================================================
Version : v24
Modified: 2026-05-18 12:43:51
Changes :
- Increased RESULT_HOLD_TIME_MS from 2000ms to 3000ms
- LCD hold time increased to 3 seconds
- DAC hold time increased to 3 seconds
- OK/NG output hold time increased to 3 seconds
========================================================
*/
