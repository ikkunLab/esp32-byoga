// =====================================================================
//  esp32-byoga  --  Phase 2 : 超爆速描画エンジン (DMA / 60fps+)
// =====================================================================
//  目的:
//    ESP32-S3 の内部 SRAM 上にフルフレームバッファ (240x240 / RGB565
//    = 115,200 byte) を確保し、SPI DMA で ST7789 へ「丸ごと」流し込む。
//    転送中は CPU が DMA に仕事を投げるだけなので、描画側の計算以外は
//    ほぼ CPU を消費しない。結果として 60fps オーバーを狙う。
//
//  構成 (ダブルバッファ + 2コア並行):
//
//    Core1 (loopTask)          Core0 (flushTask)
//    ─────────────────         ─────────────────
//    g_fb[A] に描画  ──queue──▶ g_fb[A] を DMA 転送 (11.6ms)
//    g_fb[B] に描画  ──queue──▶ g_fb[B] を DMA 転送
//      ↑ 描画と転送が重なるので、フレーム周期 = 転送時間だけになる
//
//  結果: 80MHz SPI の理論上限 1000 / 11.52ms ≒ 86.4 fps に到達。
//
//  実測はシリアル(115200)と画面左上の HUD に fps / draw / SPI 時間を表示。
//
//  配線 (board/README.md と同一):
//    TFT SCLK = GPIO 4    TFT MOSI = GPIO 5    TFT RST = GPIO 6
//    TFT DC   = GPIO 7    TFT CS   = GPIO 8    BLK = 3V3 直結
//    Button1..5 = GPIO 15,16,17,18,21 (内部プルアップ / 押下で GND)
//
//  ボタン操作:
//    BTN1 -> PLASMA      BTN2 -> WIREFRAME   BTN3 -> WAVE
//    BTN4 -> KALEIDO     BTN5 -> 次のシーンへ巡回 (BARS / MESH はここ)
//    BTN5 長押し -> HUD 表示 ON/OFF
//
//  Phase2 の変更点 (詳細は README):
//    - s_fb への直接書き込み (fbPixel / fbDisk / fbLine / fbCircle)。
//      スプライト内部は rgb565_2Byte (バイトスワップ済み) なので s_palS を使う。
//    - WAVE を「オーバードロー削減 + 高密度化」で作り直し (draw 10.38 -> 数 ms)。
//    - MESH (3D トーラス点群 1152 点) を追加。
//    - 注: ESP-DSP の f32 add/mul は S3 では aes3 実装が無く ANSI C に落ちる。
// =====================================================================

#include <LovyanGFX.hpp>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "wifi_config.h"     // WIFI_SSID / WIFI_PASS / LINK_PORT (Phase3)

// ---------------------------------------------------------------------
//  設定 (ここだけ触れば実機に合わせられる)
// ---------------------------------------------------------------------
#define PIN_TFT_SCLK   4
#define PIN_TFT_MOSI   5
#define PIN_TFT_RST    6
#define PIN_TFT_DC     7
#define PIN_TFT_CS     8
// バックライトは 3.3V 直結。GPIO で制御するならここにピン番号を入れて
// 下の LGFX クラスに lgfx::Light_PWM を追加する。
#define PIN_TFT_BL    (-1)

#define PIN_BTN1       15
#define PIN_BTN2       16
#define PIN_BTN3       17
#define PIN_BTN4       18
#define PIN_BTN5       21

#define TFT_W          240
#define TFT_H          240

// 80MHz。表示が乱れる/色が崩れる固体なら 40000000 に落とす。
#define TFT_SPI_HZ     (80 * 1000 * 1000)

#define TFT_ROTATION   0      // 0..3
#define TFT_INVERT     true   // 240x240 IPS モジュールは通常 true
#define TFT_RGB_ORDER  false  // 赤と青が入れ替わって見えるなら true

#define BTN_DEBOUNCE_MS   12
#define BTN_LONGPRESS_MS  600

// 0 = 上限なし (最大 fps を測る) / 60 などでキャップ
#define FRAME_CAP_FPS  0

// ---- Phase2 : シーン解像度 / 描画コストの調整つまみ ----
// WAVE のドット格子 (N x N)。大きくするほど密でリッチ。
#define WAVE_GRID      48
// WAVE のドット最大半径 (1..3)。s_dotHW テーブルの都合で 3 が上限。
#define WAVE_MAX_R     3
// MESH の 3D 点群 (トーラス) 解像度。NU x NV 点 (2048 点 = 「数千ドット」)。
// 実測: 1152 点で 2.75 ms / 2048 点で約 4.0 ms (HUD 込み draw)。8ms 上限に余裕あり。
#define MESH_NU        64
#define MESH_NV        32

#define SERIAL_BAUD    115200

// ---- Phase2 : ホットな関数だけ -O3 でコンパイルする ----
// Arduino 既定の -Os はループ内の独立なロードを並べ替えず、テーブル参照の
// レイテンシがそのまま出てしまう。実測 (240x240 の PLASMA) で
//   -Os : 7.61 ms  ->  -O3 : 5.83 ms  (見た目は完全に同一)
// だったので、描画系だけ -O3 にする。ビルドコマンドは変えずに済む。
#define FAST __attribute__((optimize("O3")))

// ---------------------------------------------------------------------
//  表示器ドライバ (LovyanGFX / ST7789 + SPI DMA)
// ---------------------------------------------------------------------
class LGFX_Byoga : public lgfx::LGFX_Device
{
  lgfx::Panel_ST7789 _panel;
  lgfx::Bus_SPI      _bus;

public:
  LGFX_Byoga(void)
  {
    // ---- SPI バス ----
    {
      auto cfg = _bus.config();
      cfg.spi_host    = SPI2_HOST;          // ESP32-S3 の FSPI
      cfg.spi_mode    = 0;
      cfg.freq_write  = TFT_SPI_HZ;
      cfg.freq_read   = 16 * 1000 * 1000;
      cfg.spi_3wire   = false;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;    // ★ DMA 転送 (CPU をほぼ使わない)
      cfg.pin_sclk    = PIN_TFT_SCLK;
      cfg.pin_mosi    = PIN_TFT_MOSI;
      cfg.pin_miso    = -1;                 // MISO 未接続 (読み出し無し)
      cfg.pin_dc      = PIN_TFT_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    // ---- パネル ----
    {
      auto cfg = _panel.config();
      cfg.pin_cs           = PIN_TFT_CS;
      cfg.pin_rst          = PIN_TFT_RST;
      cfg.pin_busy         = -1;
      cfg.memory_width     = TFT_W;
      cfg.memory_height    = TFT_H;
      cfg.panel_width      = TFT_W;
      cfg.panel_height     = TFT_H;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = true;
      cfg.invert           = TFT_INVERT;
      cfg.rgb_order        = TFT_RGB_ORDER;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};

static LGFX_Byoga  lcd;

// ---------------------------------------------------------------------
//  フレームバッファ (ダブルバッファ)
// ---------------------------------------------------------------------
//  g_fb[0] に描いている間に g_fb[1] を DMA 転送する、を交互に繰り返すことで
//  「描画」と「SPI 転送」を重ねる。転送律速 (11.6ms) まで詰められる。
//  g_frame は「今から描く側」を指す。シーン関数はここに描く。
static LGFX_Sprite  g_fb0(&lcd);
static LGFX_Sprite  g_fb1(&lcd);
static LGFX_Sprite* g_fb[2]    = { &g_fb0, &g_fb1 };
static LGFX_Sprite* g_frame    = nullptr;   // 現在の描画対象

// ---------------------------------------------------------------------
//  ボタン (チャタリング除去 + 長押し検出)
// ---------------------------------------------------------------------
class Button
{
public:
  explicit Button(uint8_t pin) : _pin(pin) {}

  void begin(void)
  {
    pinMode(_pin, INPUT_PULLUP);          // 押下 = LOW
    _last_raw = _stable = false;
    _t_change = millis();
    _pressed  = false;
  }

  // 押した瞬間だけ true
  bool pressed(void)
  {
    bool raw = (digitalRead(_pin) == LOW);
    uint32_t now = millis();

    if (raw != _last_raw) {               // 生の値が変わった
      _last_raw = raw;
      _t_change = now;
      _long_fired = false;
    } else if (now - _t_change >= BTN_DEBOUNCE_MS && raw != _stable) {
      _stable = raw;                      // 確定
      if (_stable) { _pressed = true; _t_press = now; return true; }
    }
    return false;
  }

  // 長押し中か (押しっぱなしの判定)
  bool longPress(void)
  {
    if (_stable && !_long_fired && (millis() - _t_press) >= BTN_LONGPRESS_MS) {
      _long_fired = true;
      return true;
    }
    return false;
  }

  bool isDown(void) const { return _stable; }

private:
  uint8_t  _pin;
  bool     _last_raw   = false;
  bool     _stable     = false;
  bool     _pressed    = false;
  bool     _long_fired = false;
  uint32_t _t_change   = 0;
  uint32_t _t_press    = 0;
};

static Button btnScene[4] = { Button(PIN_BTN1), Button(PIN_BTN2),
                              Button(PIN_BTN3), Button(PIN_BTN4) };
static Button btnCycle(PIN_BTN5);

// ---------------------------------------------------------------------
//  LUT (sin テーブル / カラーパレット)  -- 整数演算だけで描く為
// ---------------------------------------------------------------------
//  s_pal  : LovyanGFX API (pushImage / drawLine 等) に渡す「ネイティブ rgb565」
//  s_palS : スプライト内部メモリ (rgb565_2Byte = swap565) に直接書くための値。
//           直接書き込み経路は LovyanGFX を介さないので、バイトオーダを自前で
//           合わせる必要がある。depth が 16bit のどちらでも正しくなるように
//           setup 時に一度だけ判定して作る。
static uint8_t  s_sin[256];
static uint16_t s_pal[256];
static uint16_t s_palS[256];
static uint16_t s_line[TFT_W];           // 1ラインバッファ (色検証 / Phase3 受信バッファ用)

// ドット半径 r(0..3) と行オフセット dy に対する半幅 (半径 r の円盤の行スパン)。
static int8_t   s_dotHW[4][7];

// 今から描くスプライトの生バッファ (TFT_W stride / rgb565_2Byte)。
static uint16_t* s_fb = nullptr;

// ---------------------------------------------------------------------
//  Phase3 : PC からの差分ストリーム (UDP) の状態
// ---------------------------------------------------------------------
//  PC (Rust) 側が「変化した矩形」だけを送ってくる。受信は loop() の
//  コンテキストで行う (専用タスクもロックも要らない)。受け取った矩形は
//  2 枚のフレームバッファ両方へ同じ内容で書くので、どちらを転送中でも
//  内容が一致し、バッファを切り替えても差分の基準がずれない。
enum : uint8_t {
  LINK_T_PATCH  = 1,   // PC -> ESP : RGB565 の矩形 (x,y,w,h + payload)
  LINK_T_HELLO  = 2,   // ESP -> PC : 発見用ブロードキャスト (payload は ASCII)
  LINK_T_RESYNC = 3,   // ESP -> PC : 全画面を送り直して
  LINK_T_PING   = 4,   // PC -> ESP : 生存確認
  LINK_T_PONG   = 5,   // ESP -> PC : PING への応答 (payload は ASCII)
  LINK_T_FULL_END = 6, // PC -> ESP : 全画面の送り直しが終わった
};

// パケット先頭の固定ヘッダ (16 byte, リトルエンディアン)。
//   +0 magic "BYG3" / +4 type / +5 seq(u16) / +7 x / +9 y / +11 w / +13 h /
//   +15 pad (payload を 2byte 境界に乗せる為)
#define LINK_HDR         16
#define LINK_MAX_PAYLOAD 1400                  // 1 パケットの上限 (UDP/MTU 内)
#define LINK_POLL_MAX    96                    // 1 ループで処理する最大パケット数

static WiFiUDP   s_udp;
static uint8_t   s_rx[LINK_HDR + LINK_MAX_PAYLOAD];

static bool       g_linkReady    = false;  // Wi-Fi 接続 + UDP 待ち受け済み
static uint8_t    g_linkState    = 0;      // 0=未接続 1=接続中 2=接続済み
static uint32_t   g_linkT0       = 0;
static uint32_t   g_linkLastRx   = 0;      // 最後に矩形を受け取った時刻
static uint32_t   g_linkLastFull = 0;      // 最後に「全画面送り直し」を要求した時刻
static bool       g_linkNeedFull = true;   // 全画面を送り直してもらう必要がある
static uint16_t   g_linkSeq      = 0;
static bool       g_linkSeqOk    = false;
static IPAddress  g_linkPeer;
static uint16_t   g_linkPeerPort = LINK_PORT;
static bool       g_linkHavePeer = false;
static uint32_t   g_linkPkts     = 0;      // 受信パケット数 (PING 含む)
static uint32_t   g_linkBytes    = 0;      // 受信した映像バイト数
static uint32_t   g_linkRects    = 0;      // 適用した矩形数
static uint32_t   g_linkLost     = 0;      // seq の飛びから推定した取りこぼし数
static int8_t     g_linkRssi     = 0;

// MESH 用の点群ジオメトリ (Q13 固定小数 = 値 x 8192)
#define MESH_N  (MESH_NU * MESH_NV)
static int16_t  s_mesh[3][MESH_N];

static inline uint8_t sini(uint32_t i) { return s_sin[(uint8_t)i]; }

static void buildLuts(void)
{
  for (int i = 0; i < 256; ++i) {
    float a = (float)i * 6.2831853f / 256.0f;
    s_sin[i] = (uint8_t)(127.5f + 127.5f * sinf(a));
  }
  for (int i = 0; i < 256; ++i) {
    // HSV 環 -> RGB565 (彩度・明度は最大)
    uint8_t h = (uint8_t)i;
    uint8_t r, g, b;
    uint8_t seg = h >> 5;                // 0..7
    uint8_t f   = (h & 31) << 3;         // 0..248
    switch (seg) {
      case 0: r = 255; g = f;   b = 0;   break;
      case 1: r = 255 - f; g = 255; b = 0;   break;
      case 2: r = 0;   g = 255; b = f;   break;
      case 3: r = 0;   g = 255 - f; b = 255; break;
      case 4: r = f;   g = 0;   b = 255; break;
      default: r = 255; g = 0;   b = 255 - f; break;
    }
    s_pal[i] = g_frame->color565(r, g, b);
  }

  // ---- スプライト内部形式 (rgb565_2Byte) への変換表 ----
  // LGFX_Sprite は 16bpp のとき内部に swap565 (バイトスワップ済み rgb565) を
  // 保持する。直接書き込み経路はこれを使う。万一 nonswapped でも動作するよう
  // 実行時に depth を見て分岐する。
  const bool swapped = (g_frame->getColorDepth() == lgfx::color_depth_t::rgb565_2Byte);
  for (int i = 0; i < 256; ++i) {
    const uint16_t c = s_pal[i];
    s_palS[i] = swapped ? (uint16_t)((c << 8) | (c >> 8)) : c;
  }

  // ---- ドット円盤の行スパンテーブル (r=0..3) ----
  for (int r = 0; r <= 3; ++r) {
    for (int dy = -3; dy <= 3; ++dy) {
      s_dotHW[r][dy + 3] = 0;
      if (dy < -r || dy > r) continue;
      s_dotHW[r][dy + 3] = (int8_t)sqrtf((float)(r * r - dy * dy));
    }
  }
}

// ---------------------------------------------------------------------
//  MESH の点群 (回転トーラス) を Q13 固定小数で前計算する
// ---------------------------------------------------------------------
static void buildMesh(void)
{
  const float R = 1.0f, rm = 0.42f;
  int k = 0;
  for (int i = 0; i < MESH_NU; ++i) {
    const float u  = (float)i * 6.2831853f / MESH_NU;
    const float cu = cosf(u), su = sinf(u);
    for (int j = 0; j < MESH_NV; ++j) {
      const float v  = (float)j * 6.2831853f / MESH_NV;
      const float cv = cosf(v), sv = sinf(v);
      const float rr = R + rm * cv;
      s_mesh[0][k] = (int16_t)( rr * cu * 8192.0f);   // x
      s_mesh[1][k] = (int16_t)( rm * sv * 8192.0f);   // y
      s_mesh[2][k] = (int16_t)( rr * su * 8192.0f);   // z
      ++k;
    }
  }
}

// ---------------------------------------------------------------------
//  直接描画ヘルパ (LovyanGFX を通さず s_fb に書く)
//  s_palS と併せて使うこと。スプライトの stride は TFT_W (=_bitwidth)。
// ---------------------------------------------------------------------
static inline void fbPixel(int x, int y, uint16_t c)
{
  if ((unsigned)x < (unsigned)TFT_W && (unsigned)y < (unsigned)TFT_H)
    s_fb[(size_t)y * TFT_W + x] = c;
}

// 半径 r (0..3) の円盤を行単位でまとめて書く。LovyanGFX の fillCircle より
// クリップ判定・関数呼び出しが少なく、塗り重ね(オーバードロー)の無駄も削れる。
static inline void fbDisk(int x, int y, int r, uint16_t c)
{
  if ((unsigned)r > 3u) r = 3;
  const int8_t* hw = s_dotHW[r];
  for (int dy = -r; dy <= r; ++dy) {
    const int yy = y + dy;
    if ((unsigned)yy >= (unsigned)TFT_H) continue;
    const int wd = hw[dy + 3];
    int x0 = x - wd, x1 = x + wd;
    if (x0 < 0) x0 = 0;
    if (x1 >= TFT_W) x1 = TFT_W - 1;
    if (x0 > x1) continue;
    uint16_t* p = s_fb + (size_t)yy * TFT_W;
    for (int xx = x0; xx <= x1; ++xx) p[xx] = c;
  }
}

// Bresenham 直線 (生バッファへ)。細い線を大量に引く用途向け。
static void fbLine(int x0, int y0, int x1, int y1, uint16_t c)
{
  int dx =  abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    fbPixel(x0, y0, c);
    if (x0 == x1 && y0 == y1) break;
    const int e2 = err << 1;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

// 中抜き円 (生バッファへ)
static void fbCircle(int cx, int cy, int r, uint16_t c)
{
  if (r < 1) return;
  int x = r, y = 0, err = 1 - r;
  while (x >= y) {
    fbPixel(cx + x, cy + y, c); fbPixel(cx - x, cy + y, c);
    fbPixel(cx + x, cy - y, c); fbPixel(cx - x, cy - y, c);
    fbPixel(cx + y, cy + x, c); fbPixel(cx - y, cy + x, c);
    fbPixel(cx + y, cy - x, c); fbPixel(cx - y, cy - x, c);
    ++y;
    if (err < 0) err += 2 * y + 1;
    else { --x; err += 2 * (y - x) + 1; }
  }
}

// ---------------------------------------------------------------------
//  色の自己検証 : 直接書き込みが LovyanGFX 経由と一致するか
// ---------------------------------------------------------------------
//  同じ色を「s_fb へ直接」書いた場合と「drawPixel API」で書いた場合の
//  メモリ上の値を比較する。スプライト内部形式を誤ると絵の色が壊れるので、
//  起動時に検証してシリアルに出す (目視できない遠隔作業でも安全)。
static bool selfTestColor(void)
{
  if (!s_fb) { Serial.println("[COLORTEST] no framebuffer"); return false; }
  const int x = 3, y = 3;
  bool ok = true;
  for (int i = 0; i < 256; i += 17) {
    s_fb[(size_t)y * TFT_W + x] = s_palS[i];          // 直接書き込み
    const uint16_t got = s_fb[(size_t)y * TFT_W + x];
    g_frame->drawPixel(x, y, s_pal[i]);               // LovyanGFX 経由
    const uint16_t ref = s_fb[(size_t)y * TFT_W + x];
    if (got != ref) {
      ok = false;
      Serial.printf("[COLORTEST] NG i=%d direct=%04X api=%04X\n", i, got, ref);
    }
  }
  Serial.printf("[COLORTEST] %s\n", ok ? "OK (direct == LovyanGFX)" : "FAIL");

  // pushImage(uint16_t*) がソースをどう解釈するか (raw copy / swap 変換) を調べる。
  // Phase3 で画素を自前で流し込むときのバイトオーダ確定に必要。
  int raw = 0, conv = 0, other = 0;
  for (int i = 0; i < 256; i += 17) {
    s_line[0] = s_pal[i];
    g_frame->pushImage(x, y, 1, 1, s_line);
    const uint16_t got = s_fb[(size_t)y * TFT_W + x];
    if      (got == s_pal[i])  ++raw;    // そのまま (src=swap565 扱い)
    else if (got == s_palS[i]) ++conv;   // 変換 (src=rgb565 扱い)
    else                       ++other;
  }
  Serial.printf("[PUSHIMAGE] rawcopy=%d converted=%d other=%d\n", raw, conv, other);
  return ok;
}

// ---------------------------------------------------------------------
//  シーン 0 : PLASMA (LUT + 整数のみ)
//  Phase2: 1 画素あたりの「テーブル参照 4 回 + ストア 1 回」だけになるようにした。
//  sini() の関数呼び出しと dx*dx の毎画素乗算を消し、添字は加算で進める。
//  画素数と数式は旧版と完全に同じ (見た目は不変)。
//  FAST (-O3) が必須。付けないと参照レイテンシが露出して 5.83ms が 7.61ms になる。
// ---------------------------------------------------------------------
FAST static void scenePlasma(uint32_t t)
{
  const uint32_t t1 = (t * 40) >> 10;
  const uint32_t t2 = (t * 64) >> 10;
  const uint32_t t3 = (t * 96) >> 10;
  const uint32_t t4 = (t * 24) >> 10;

  const uint8_t*  __restrict S  = s_sin;
  const uint16_t* __restrict P  = s_palS;
  uint16_t*       __restrict fb = s_fb;

  for (int y = 0; y < TFT_H; ++y) {
    const int      dy  = y - 120;
    const int      dy2 = dy * dy;
    const uint8_t  sy  = S[(uint8_t)(y * 2 + t2)];
    uint16_t* const row = fb + (size_t)y * TFT_W;

    uint32_t i1 = t1;                   // x + t1
    uint32_t i3 = (uint32_t)y + t3;     // x + y + t3
    int dx = -120, d2 = dx * dx;        // d2 = dx*dx (加算で更新する)
    for (int x = 0; x < TFT_W; ++x) {
      const uint32_t v = (uint32_t)S[(uint8_t)i1]
                       + sy
                       + S[(uint8_t)i3]
                       + S[(uint8_t)((uint32_t)((d2 + dy2) >> 6) + t4)];
      row[x] = P[v & 255];
      ++i1; ++i3;
      d2 += 2 * dx + 1; ++dx;           // (dx+1)^2 = dx^2 + 2dx + 1
    }
  }
}

// ---------------------------------------------------------------------
//  シーン 1 : WIREFRAME (回転する立方体 + 星)
// ---------------------------------------------------------------------
struct V3 { float x, y, z; };

FAST static void sceneWire(uint32_t t)
{
  static const V3 v[8] = {
    {-1,-1,-1}, { 1,-1,-1}, { 1, 1,-1}, {-1, 1,-1},
    {-1,-1, 1}, { 1,-1, 1}, { 1, 1, 1}, {-1, 1, 1},
  };
  static const uint8_t e[12][2] = {
    {0,1},{1,2},{2,3},{3,0}, {4,5},{5,6},{6,7},{7,4}, {0,4},{1,5},{2,6},{3,7},
  };

  g_frame->fillScreen(g_frame->color565(0, 0, 0));

  const float a = t * 0.0009f, b = t * 0.0013f;
  const float sa = sinf(a), ca = cosf(a);
  const float sb = sinf(b), cb = cosf(b);

  int px[8], py[8];
  for (int i = 0; i < 8; ++i) {
    // Y 回転 -> X 回転
    float x = v[i].x * cb + v[i].z * sb;
    float z = -v[i].x * sb + v[i].z * cb;
    float y = v[i].y * ca - z * sa;
    z = v[i].y * sa + z * ca;

    float d = z + 3.2f;                       // 透視投影
    float s = 260.0f / (d > 0.1f ? d : 0.1f);
    px[i] = 120 + (int)(x * s);
    py[i] = 120 + (int)(y * s);
  }

  for (int i = 0; i < 12; ++i) {
    uint8_t h = (uint8_t)((i * 21) + (t >> 3));
    g_frame->drawLine(px[e[i][0]], py[e[i][0]], px[e[i][1]], py[e[i][1]], s_pal[h]);
  }

  // 背景の星 (パラパラ動くドット)
  for (int i = 0; i < 60; ++i) {
    uint32_t h = i * 2654435761u;
    int x = (int)((h >> 8) + (t >> 2) * (1 + (i & 3))) & 0xFF;
    int y = (int)((h >> 20) + (t >> 3)) & 0xFF;
    g_frame->drawPixel(x, y, s_pal[(h >> 3) & 255]);
  }

  g_frame->setTextDatum(lgfx::textdatum_t::top_left);
  g_frame->setFont(&fonts::Font2);
  g_frame->setTextColor(s_pal[(t >> 4) & 255], g_frame->color565(0, 0, 0));
  g_frame->drawString("WIREFRAME", 6, 6);
}

// ---------------------------------------------------------------------
//  シーン 2 : WAVE (ドット格子が sin 場でうねる)
// ---------------------------------------------------------------------
//  Phase1 は 1600 個の fillCircle (半径最大6 / 1ドット平均 ~47px) で
//  オーバードローが多く draw 10.38ms だった。ここでは
//   (1) fbDisk で行単位に直接書き込む (呼び出し・クリップ判定を削減)
//   (2) ドット半径を 1..3 に抑えて塗り重ねを ~1/3 に削る
//   (3) そのぶん格子を密にして (48x48 = 2304 ドット) 見た目をリッチにする
FAST static void sceneWave(uint32_t t)
{
  g_frame->fillScreen(g_frame->color565(4, 0, 12));

  const int N = WAVE_GRID;              // WAVE_GRID x WAVE_GRID ドット
  const int step = TFT_W / N;           // 5 px (48 のとき)
  const uint32_t tt = t >> 1;

  for (int gy = 0; gy < N; ++gy) {
    const int dy = gy - N / 2;
    const int ybase = gy * step + step / 2;
    for (int gx = 0; gx < N; ++gx) {
      const int dx = gx - N / 2;
      const uint32_t r2 = (uint32_t)(dx * dx + dy * dy);
      const uint32_t v = sini(gx * 13 + tt)
                       + sini(gy * 17 - tt)
                       + sini((r2 * 3) - tt * 2);
      int r = 1 + (int)(v >> 7);
      if (r > WAVE_MAX_R) r = WAVE_MAX_R;

      const int x = gx * step + step / 2;
      const int y = ybase + ((int)(v >> 3) - 48);   // -48..+47 px
      fbDisk(x, y, r, s_palS[v & 255]);
    }
  }
}

// ---------------------------------------------------------------------
//  シーン 3 : KALEIDO (中心から万華鏡状に線を撒く)
// ---------------------------------------------------------------------
//  Phase1 は 12 アーム。fbLine (Bresenham) で自前描画にしてコストを抑えつつ
//  20 アーム + リング 3 本に増やして情報量を上げる。
FAST static void sceneKaleido(uint32_t t)
{
  g_frame->fillScreen(g_frame->color565(0, 0, 10));

  const int cx = 120, cy = 120;
  const int arms = 20;
  for (int i = 0; i < arms; ++i) {
    const uint32_t ph = (i * 256 / arms) + (t >> 3);
    const int len = 80 + (int)sini(ph * 3);
    const int x1 = cx + (int)(sini(ph) - 128) * len / 128;
    const int y1 = cy + (int)(sini(ph + 64) - 128) * len / 128;
    fbLine(cx, cy, x1, y1, s_palS[ph & 255]);

    // 万華鏡ミラー (点対称 / 軸対称)
    fbLine(cx, cy, 240 - x1, y1,       s_palS[(ph + 85) & 255]);
    fbLine(cx, cy, x1,      240 - y1,  s_palS[(ph + 170) & 255]);
    fbLine(cx, cy, 240 - x1, 240 - y1, s_palS[(ph + 42) & 255]);
  }

  const int breathe = (int)sini(t >> 4) / 6;
  for (int k = 0; k < 3; ++k) {
    fbCircle(cx, cy, 30 + k * 30 + breathe, s_palS[(t >> 3) + k * 60 & 255]);
  }
}

// ---------------------------------------------------------------------
//  シーン 4 : BARS (カラーバー + 動くグラデ / 負荷テスト用)
// ---------------------------------------------------------------------
FAST static void sceneBars(uint32_t t)
{
  const int bars = 8;
  for (int i = 0; i < bars; ++i) {
    int h = (i * 256 / bars + (t >> 3)) & 255;
    g_frame->fillRect(i * TFT_W / bars, 0, TFT_W / bars, 120, s_pal[h]);
  }
  for (int y = 120; y < TFT_H; ++y) {
    int v = ((y - 120) * 2 + (int)(t >> 2)) & 255;
    uint16_t* const row = s_fb + (size_t)y * TFT_W;   // 直接書き込み
    for (int x = 0; x < TFT_W; ++x) {
      row[x] = s_palS[(v + x) & 255];
    }
  }
  g_frame->setTextDatum(lgfx::textdatum_t::middle_center);
  g_frame->setFont(&fonts::Font4);
  g_frame->setTextColor(g_frame->color565(255, 255, 255), g_frame->color565(0, 0, 0));
  g_frame->drawString("BYOGA", 120, 60);
}

// ---------------------------------------------------------------------
//  シーン 5 : MESH (回転する 3D トーラス点群 / 1152 ドット)
// ---------------------------------------------------------------------
//  Phase2 で追加。数千ドット級の 3D を「転送窓 11.58ms」に収める実証用。
//  ジオメトリは setup で Q13 固定小数に前計算し、毎フレームは回転+投影+
//  深度色の付与だけを行う。書き込みは s_fb へ 1 ドット 1 store。
//
//  注: ESP-DSP の f32 ベクトル演算 (dsps_add_f32 / dsps_mul_f32) は
//      ESP32-S3 では aes3 実装が無く ANSI C にフォールバックするため
//      ここでは使わない (S3 用の aes3 は dotprod/matrix/FFT/int16 のみ)。
//      このシーンの律速は演算ではなくメモリ書き込みなので、そもそも
//      DSP 化の利得は小さい。実測は README を参照。
FAST static void sceneMesh(uint32_t t)
{
  g_frame->fillScreen(g_frame->color565(0, 0, 10));

  const float a = t * 0.0006f, b = t * 0.0009f;
  const float sa = sinf(a), ca = cosf(a);
  const float sb = sinf(b), cb = cosf(b);
  constexpr float INV = 1.0f / 8192.0f;

  uint16_t* const fb  = s_fb;
  const uint8_t hue0  = (uint8_t)(t >> 3);

  for (int i = 0; i < MESH_N; ++i) {
    const float x = s_mesh[0][i] * INV;
    const float y = s_mesh[1][i] * INV;
    const float z = s_mesh[2][i] * INV;

    // Y 回転 -> X 回転
    float xx =  x * cb + z * sb;
    float zz = -x * sb + z * cb;
    float yy =  y * ca - zz * sa;
    zz       =  y * sa + zz * ca;

    const float d = zz + 3.0f;                       // 透視投影
    const float s = 340.0f / (d > 0.2f ? d : 0.2f);
    const int px = 120 + (int)(xx * s);
    const int py = 120 + (int)(yy * s);
    if ((unsigned)px >= (unsigned)TFT_W || (unsigned)py >= (unsigned)TFT_H) continue;

    const uint8_t hue = (uint8_t)(hue0 + (int)(d * 24.0f));
    fb[(size_t)py * TFT_W + px] = s_palS[hue];
  }

  g_frame->setTextDatum(lgfx::textdatum_t::top_left);
  g_frame->setFont(&fonts::Font2);
  g_frame->setTextColor(s_pal[(t >> 4) & 255], g_frame->color565(0, 0, 0));
  g_frame->drawString("MESH", 6, 6);
}

// ---------------------------------------------------------------------
//  シーン 6 : LINK (Phase3 / PC から来た差分矩形をそのまま映す)
// ---------------------------------------------------------------------
//  このシーンだけは「描かない」。受信した矩形は linkPoll() がフレームバッファ
//  へ直接書くので、ここで塗り潰すと受信内容を消してしまう。無信号のときだけ
//  プレースホルダを描く (受信が 1.5 秒途切れたら)。
FAST static void sceneLink(uint32_t t)
{
  (void)t;
  if (g_linkReady && (uint32_t)(millis() - g_linkLastRx) < 1500) return;

  g_frame->fillScreen(g_frame->color565(0, 0, 0));
  g_frame->setTextDatum(lgfx::textdatum_t::middle_center);
  g_frame->setFont(&fonts::Font4);
  g_frame->setTextColor(g_frame->color565(120, 200, 255), g_frame->color565(0, 0, 0));
  g_frame->drawString("LINK", 120, 96);
  g_frame->setFont(&fonts::Font2);
  g_frame->setTextColor(g_frame->color565(150, 150, 150), g_frame->color565(0, 0, 0));
  g_frame->drawString(g_linkReady ? "waiting for PC..." : "connecting wifi...", 120, 132);
  g_frame->setTextDatum(lgfx::textdatum_t::top_left);
}

// ---------------------------------------------------------------------
//  シーン管理
// ---------------------------------------------------------------------
typedef void (*render_t)(uint32_t t);

struct Scene { const char *name; render_t render; };

static const Scene SCENES[] = {
  { "PLASMA",    scenePlasma  },
  { "WIREFRAME", sceneWire    },
  { "WAVE",      sceneWave    },
  { "KALEIDO",   sceneKaleido },
  { "BARS",      sceneBars    },
  { "MESH",      sceneMesh    },
  { "LINK",      sceneLink    },
};
static const int SCENE_COUNT = sizeof(SCENES) / sizeof(SCENES[0]);

// LINK シーンの添字 (最後尾)。受信矩形を適用してよいのはこのシーンのときだけ。
constexpr int LINK_SCENE = 6;

static int  g_scene = 0;
static bool g_hud   = true;

// ---------------------------------------------------------------------
//  Phase3 : PC リンク (Wi-Fi UDP / 差分矩形の受信と適用)
// ---------------------------------------------------------------------
//  プロトコル (すべてリトルエンディアン)
//    +0  "BYG3"          magic
//    +4  type  u8        1=PATCH 2=HELLO 3=RESYNC 4=PING 5=PONG 6=FULL_END
//    +5  seq   u16       PATCH の通し番号 (取りこぼし検出用)
//    +7  x     u16       +9 y u16 / +11 w u16 / +13 h u16
//    +15 pad   u8        (payload を 2byte 境界に乗せる)
//    +16 payload         PATCH: w*h*2 byte の RGB565 (LE)
//  MTU に収めるため、PC は大きい矩形を横帯 (strip) に分割して送る。
static inline uint16_t rd16(const uint8_t* p)
{
  return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

// RGB565 (LE) の矩形を 2 枚のフレームバッファへ書く。
// スプライト内部は swap565 なのでバイトスワップが必要。
// 1 ラインを s_line に変換し、両バッファへ memcpy する (変換 1 回 + コピー 2 回)。
FAST static void linkBlitRect(int x, int y, int w, int h, const uint8_t* src)
{
  uint16_t* const b0 = (uint16_t*)g_fb[0]->getBuffer();
  uint16_t* const b1 = g_fb[1]->getBuffer() ? (uint16_t*)g_fb[1]->getBuffer() : nullptr;
  const uint8_t*  p  = src;

  for (int r = 0; r < h; ++r) {
    for (int i = 0; i < w; ++i) {
      const uint16_t c = (uint16_t)(p[2 * i] | ((uint16_t)p[2 * i + 1] << 8));
      s_line[i] = (uint16_t)((c << 8) | (c >> 8));
    }
    p += (size_t)w * 2;
    const size_t off = (size_t)(y + r) * TFT_W + x;
    memcpy(b0 + off, s_line, (size_t)w * 2);
    if (b1) memcpy(b1 + off, s_line, (size_t)w * 2);
  }
}

// ヘッダ + ASCII 本文の小さいパケット (HELLO / PONG / RESYNC) を送る。
static void linkSendSmall(const IPAddress& ip, uint16_t port, uint8_t type, const char* msg)
{
  uint8_t hdr[LINK_HDR] = {0};
  memcpy(hdr, "BYG3", 4);
  hdr[4] = type;
  s_udp.beginPacket(ip, port);
  s_udp.write(hdr, LINK_HDR);
  if (msg) s_udp.write((const uint8_t*)msg, strlen(msg));
  s_udp.endPacket();
}

// LINK シーンのときだけ Wi-Fi を繋ぐ (デモ描画中は Wi-Fi を初期化しない)。
static void linkEnsure(void)
{
  static uint32_t t_retry = 0;

  switch (g_linkState) {
    case 0:                                   // 未接続
      if (millis() < t_retry) return;
      if (strcmp(WIFI_SSID, "YOUR_SSID_HERE") == 0) {
        static bool warned = false;
        if (!warned) {
          warned = true;
          Serial.println("[LINK] wifi_config.h の WIFI_SSID / WIFI_PASS が未設定です");
        }
        t_retry = millis() + 10000;
        return;
      }
      Serial.printf("[LINK] Wi-Fi 接続開始 ssid=%s\n", WIFI_SSID);
      WiFi.persistent(false);
      WiFi.mode(WIFI_STA);
      WiFi.setSleep(false);                   // レイテンシ優先
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      g_linkState = 1;
      g_linkT0    = millis();
      break;

    case 1:                                   // 接続中
      if (WiFi.status() == WL_CONNECTED) {
        s_udp.begin(LINK_PORT);
        g_linkReady    = true;
        g_linkState    = 2;
        g_linkNeedFull = true;                // 起動時は全画面をもらう
        g_linkRssi     = (int8_t)WiFi.RSSI();
        Serial.printf("[LINK] connected  ip=%s  port=%d  rssi=%d\n",
                      WiFi.localIP().toString().c_str(), LINK_PORT, (int)WiFi.RSSI());
      } else if ((uint32_t)(millis() - g_linkT0) > 20000) {
        Serial.println("[LINK] connect timeout (SSID / パスワードを確認)");
        WiFi.disconnect(true);
        g_linkState = 0;
        t_retry     = millis() + 15000;
      }
      break;

    case 2:                                   // 接続済み
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[LINK] disconnected -> 再接続します");
        g_linkReady = false;
        g_linkSeqOk = false;
        g_linkState = 0;
        t_retry     = 0;
      } else {
        g_linkRssi = (int8_t)WiFi.RSSI();
      }
      break;
  }
}

// UDP を読みきって矩形を適用する。loop() から毎回呼ぶ (ノンブロッキング)。
static void linkPoll(void)
{
  if (!g_linkReady) return;

  for (int guard = 0; guard < LINK_POLL_MAX; ++guard) {
    const int avail = s_udp.parsePacket();
    if (avail <= 0) break;

    const int n   = (avail > (int)sizeof(s_rx)) ? (int)sizeof(s_rx) : avail;
    const int got = s_udp.read(s_rx, n);
    if (avail > n) s_udp.flush();
    if (got < LINK_HDR || memcmp(s_rx, "BYG3", 4) != 0) continue;

    g_linkPeer     = s_udp.remoteIP();
    g_linkPeerPort = s_udp.remotePort();
    g_linkHavePeer = true;
    ++g_linkPkts;

    const uint8_t type = s_rx[4];

    if (type == LINK_T_PING) {
      char msg[48];
      snprintf(msg, sizeof(msg), "240x240 rssi=%d port=%d", (int)WiFi.RSSI(), LINK_PORT);
      linkSendSmall(g_linkPeer, g_linkPeerPort, LINK_T_PONG, msg);
      continue;
    }
    if (type == LINK_T_FULL_END) {            // 「全画面を送り終えた」通知
      g_linkNeedFull = false;
      continue;
    }
    if (type != LINK_T_PATCH) continue;

    const uint16_t seq = rd16(s_rx + 5);
    const int x = rd16(s_rx + 7),  y = rd16(s_rx + 9);
    const int w = rd16(s_rx + 11), h = rd16(s_rx + 13);
    if (w <= 0 || h <= 0 || x + w > TFT_W || y + h > TFT_H) continue;
    if (got < LINK_HDR + w * h * 2) continue;

    if (g_linkSeqOk) {                        // seq の飛び = 取りこぼし
      const uint16_t d = (uint16_t)(seq - g_linkSeq);
      if (d != 1) {
        g_linkLost    += (d == 0) ? 1u : (uint32_t)(d - 1);
        g_linkNeedFull = true;
      }
    }
    g_linkSeq    = seq;
    g_linkSeqOk  = true;
    g_linkLastRx = millis();
    ++g_linkRects;
    g_linkBytes += (uint32_t)w * h * 2;

    if (g_scene == LINK_SCENE) linkBlitRect(x, y, w, h, s_rx + LINK_HDR);
  }

  // 全画面の送り直しが必要なら要求する (0.5 秒間隔)。PC は送り終えると
  // FULL_END を返してくるので、それで要求が解除される。
  if (g_linkNeedFull && g_linkHavePeer &&
      (uint32_t)(millis() - g_linkLastFull) > 500) {
    linkSendSmall(g_linkPeer, g_linkPeerPort, LINK_T_RESYNC, nullptr);
    g_linkLastFull = millis();
  }

  // 自動発見用 HELLO (2 秒毎のブロードキャスト)。PC 側は --esp 省略時に使う。
  static uint32_t t_hello = 0;
  if ((uint32_t)(millis() - t_hello) > 2000) {
    t_hello = millis();
    char msg[48];
    snprintf(msg, sizeof(msg), "240x240 rssi=%d port=%d", (int)WiFi.RSSI(), LINK_PORT);
    linkSendSmall(IPAddress(255, 255, 255, 255), LINK_PORT, LINK_T_HELLO, msg);
  }
}

// 1 秒毎にリンクの状態を出す ([STAT] とは別行)。
static void linkStatsTick(void)
{
  static uint32_t t_prev = 0;
  static uint32_t pkts = 0, bytes = 0, rects = 0, lost = 0;

  if (!g_linkReady) { t_prev = millis(); return; }

  const uint32_t now = millis();
  if ((uint32_t)(now - t_prev) < 1000) return;
  const float sec = (now - t_prev) / 1000.0f;

  const uint32_t d_pkts  = g_linkPkts  - pkts;
  const uint32_t d_bytes = g_linkBytes - bytes;
  const uint32_t d_rects = g_linkRects - rects;
  const uint32_t d_lost  = g_linkLost  - lost;

  if (Serial) {
    Serial.printf("[LINK] rx %.1f pkt/s | %.1f kbit/s | rects %u/s | lost %u | rssi %d | peer %u.%u.%u.%u:%u | heap %u%s\n",
                  d_pkts / sec, (d_bytes * 8.0f / 1000.0f) / sec, (unsigned)d_rects,
                  (unsigned)d_lost, (int)g_linkRssi,
                  g_linkPeer[0], g_linkPeer[1], g_linkPeer[2], g_linkPeer[3],
                  (unsigned)g_linkPeerPort, (unsigned)ESP.getFreeHeap(),
                  (g_scene == LINK_SCENE) ? "" : " (bg)");
  }
  pkts = g_linkPkts; bytes = g_linkBytes; rects = g_linkRects; lost = g_linkLost;
  t_prev = now;
}

// ---------------------------------------------------------------------
//  転送エンジン : Core0 の専用タスクが DMA を回し続ける
// ---------------------------------------------------------------------
static const int FB_COUNT = 2;

static QueueHandle_t g_q_free  = nullptr;   // 空きバッファ (描画側が取る)
static QueueHandle_t g_q_flush = nullptr;   // 転送待ちバッファ (転送側が取る)
static bool          g_double  = false;     // ダブルバッファが有効か

// ---- 計測用 (flush タスクが書き、描画側が読む) ----
static volatile uint32_t g_frames   = 0;
static volatile uint32_t g_t_prev   = 0;
static volatile float    g_fps      = 0;
static volatile uint32_t g_draw_us  = 0;    // 描画 (CPU) に使った時間
static volatile uint32_t g_spi_us   = 0;    // DMA 転送に使った時間
static volatile uint32_t g_draw_sum = 0;
static volatile uint32_t g_spi_sum  = 0;
static uint32_t          g_draw_of[FB_COUNT] = { 0, 0 };  // バッファ毎の描画時間
static uint32_t          g_draw_ema[FB_COUNT] = { 0, 0 }; // バッファ毎の描画時間 (指数平均)

// 1秒ごとに fps を確定してシリアルへ出す (flush タスクと同期モードの両方から呼ぶ)
static void statsTick(uint32_t draw_us, uint32_t spi_us)
{
  g_draw_us = draw_us;
  g_spi_us  = spi_us;
  g_draw_sum += draw_us;
  g_spi_sum  += spi_us;
  ++g_frames;

  const uint32_t now = millis();
  if (g_t_prev == 0) { g_t_prev = now; return; }
  if (now - g_t_prev < 1000) return;

  const float sec = (now - g_t_prev) / 1000.0f;
  g_fps = g_frames / sec;
  const uint32_t avg_draw = g_draw_sum / (g_frames ? g_frames : 1);
  const uint32_t avg_spi  = g_spi_sum  / (g_frames ? g_frames : 1);
  if (Serial) {
    Serial.printf("[STAT] %.1f fps | draw %u.%02u ms | spi %u.%02u ms | d0 %u.%02u d1 %u.%02u | frames %u | heap %u | %uMHz\n",
                  g_fps,
                  (unsigned)(avg_draw / 1000), (unsigned)((avg_draw / 10) % 100),
                  (unsigned)(avg_spi / 1000),  (unsigned)((avg_spi / 10) % 100),
                  (unsigned)(g_draw_ema[0] / 1000), (unsigned)((g_draw_ema[0] / 10) % 100),
                  (unsigned)(g_draw_ema[1] / 1000), (unsigned)((g_draw_ema[1] / 10) % 100),
                  (unsigned)g_frames, (unsigned)ESP.getFreeHeap(),
                  (unsigned)getCpuFrequencyMhz());
  }
  g_frames = 0; g_draw_sum = 0; g_spi_sum = 0;
  g_t_prev = now;
}

// DMA 転送専用タスク (Core0 固定)。描画は Core1 の loopTask が行うので、
// 「転送しながら次のフレームを描く」が本当に並行になる。
static void flushTask(void*)
{
  int idx;
  for (;;) {
    if (xQueueReceive(g_q_flush, &idx, portMAX_DELAY) != pdTRUE) continue;

    const uint32_t t0 = micros();
    g_fb[idx]->pushSprite(0, 0);          // ← 115,200 byte を 1 回の DMA で転送
    const uint32_t t1 = micros();

    statsTick(g_draw_of[idx], t1 - t0);

    xQueueSend(g_q_free, &idx, portMAX_DELAY);   // バッファを返却
  }
}

FAST static void drawHud(void)
{
  if (!g_hud) return;
  char buf[48];
  snprintf(buf, sizeof(buf), "%4.0ffps d%2u.%um s%2u.%um",
           g_fps,
           (unsigned)(g_draw_us / 1000), (unsigned)((g_draw_us / 100) % 10),
           (unsigned)(g_spi_us / 1000),  (unsigned)((g_spi_us / 100) % 10));

  g_frame->setFont(&fonts::Font2);
  g_frame->setTextDatum(lgfx::textdatum_t::top_left);
  g_frame->setTextColor(g_frame->color565(255, 255, 200), g_frame->color565(0, 0, 0));
  g_frame->fillRect(0, 0, 168, 16, g_frame->color565(0, 0, 0));
  g_frame->drawString(buf, 3, 1);
  g_frame->drawString(SCENES[g_scene].name, 172, 1);
}

// ---------------------------------------------------------------------
//  setup
// ---------------------------------------------------------------------
void setup(void)
{
  Serial.begin(SERIAL_BAUD);
  // ★ 超重要: ホスト(PC)がシリアルを開いていない時に printf でブロックして
  //   fps が落ちるのを防ぐ。0 = 送れなければ即捨てる (ノンブロッキング)。
  Serial.setTxTimeoutMs(0);
  delay(200);
  Serial.println();
  Serial.println("===== esp32-byoga : fast-DMA engine (Phase3 PC link) =====");

  lcd.init();
  lcd.setRotation(TFT_ROTATION);

  // フレームバッファを内部 SRAM の DMA 可能領域に確保する。
  // (PSRAM に置くと pushSprite が DMA を使わない = 遅くなる)
  // ダブルバッファなので 2 枚 = 115,200 x 2 = 230,400 byte を内部 SRAM に置く。
  int allocated = 0;
  for (int i = 0; i < FB_COUNT; ++i) {
    g_fb[i]->setColorDepth(16);
    g_fb[i]->setPsram(false);
    if (!g_fb[i]->createSprite(TFT_W, TFT_H)) {
      g_fb[i]->setPsram(true);
      if (!g_fb[i]->createSprite(TFT_W, TFT_H)) break;
    }
    ++allocated;
  }
  g_frame = g_fb[0];
  s_fb    = (uint16_t*)g_frame->getBuffer();
  if (allocated == 0) {
    Serial.println("[FATAL] フレームバッファを確保できません");
    while (true) delay(1000);
  }
  Serial.printf("[INFO] framebuffer %d/%d  buf0=%p  buf1=%p  size=%u  freeHeap=%u\n",
                allocated, FB_COUNT, g_fb[0]->getBuffer(), g_fb[1]->getBuffer(),
                (unsigned)g_fb[0]->bufferLength(), (unsigned)ESP.getFreeHeap());

  // ---- 転送エンジン起動 (2枚目が取れた時だけダブルバッファ) ----
  g_q_free  = xQueueCreate(FB_COUNT, sizeof(int));
  g_q_flush = xQueueCreate(FB_COUNT, sizeof(int));
  if (allocated >= 2 && g_q_free && g_q_flush) {
    for (int i = 0; i < FB_COUNT; ++i) xQueueSend(g_q_free, &i, 0);
    if (xTaskCreatePinnedToCore(flushTask, "flush", 4096, nullptr, 5, nullptr, 0) == pdPASS) {
      g_double = true;
    } else {
      Serial.println("[WARN] 転送タスクを作成できず -> 同期モード");
    }
  }
  if (g_double) {
    Serial.println("[INFO] ダブルバッファ + Core0 転送タスク 有効");
  } else {
    Serial.println("[WARN] 内部 SRAM 不足 -> 同期モード (単一バッファ / 約72fps)");
  }

  buildLuts();
  buildMesh();
  Serial.printf("[INFO] colorDepth=0x%04X (rgb565_2Byte=%s)  meshPoints=%d\n",
                (unsigned)g_fb[0]->getColorDepth(),
                (g_fb[0]->getColorDepth() == lgfx::color_depth_t::rgb565_2Byte) ? "yes" : "no",
                MESH_N);

  for (auto &b : btnScene) b.begin();
  btnCycle.begin();

  selfTestColor();

  lcd.fillScreen(lcd.color565(0, 0, 0));
  lcd.setBrightness(255);        // Light 未設定なら no-op
  Serial.println("[INFO] buttons: 15/16/17/18/21 (pull-up, active LOW)");
  Serial.println("[INFO] serial cmd: 1-7=scene  n=next  h=HUD  c=colorTest  i=info");
  Serial.println("[INFO] scene 7 = LINK (PC からの UDP 差分ストリームを表示)");
  Serial.println("[READY]");
}

// ---------------------------------------------------------------------
//  loop
// ---------------------------------------------------------------------
void loop(void)
{
  // ---- シリアルコマンド (Phase2: 計測・検証用) ----
  //  ボタンを押さなくても全シーンを計測できるようにする。
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch >= '1' && ch < '1' + SCENE_COUNT) {
      g_scene = ch - '1';
      Serial.printf("[SCENE] %s\n", SCENES[g_scene].name);
    } else if (ch == 'n') {
      g_scene = (g_scene + 1) % SCENE_COUNT;
      Serial.printf("[SCENE] %s\n", SCENES[g_scene].name);
    } else if (ch == 'h') {
      g_hud = !g_hud;
      Serial.printf("[HUD] %s\n", g_hud ? "ON" : "OFF");
    } else if (ch == 'c') {
      selfTestColor();
    } else if (ch == 'i') {
      Serial.printf("[INFO] scene=%s hud=%d freeHeap=%u\n",
                    SCENES[g_scene].name, (int)g_hud, (unsigned)ESP.getFreeHeap());
      if (g_linkReady) {
        Serial.printf("[LINK] ip=%s rssi=%d pkts=%u bytes=%u rects=%u lost=%u peerOK=%d\n",
                      WiFi.localIP().toString().c_str(), (int)g_linkRssi,
                      (unsigned)g_linkPkts, (unsigned)g_linkBytes,
                      (unsigned)g_linkRects, (unsigned)g_linkLost, (int)g_linkHavePeer);
      } else {
        Serial.printf("[LINK] not connected (state=%u)\n", (unsigned)g_linkState);
      }
    }
  }

  // ---- ボタン ----
  for (int i = 0; i < 4; ++i) {
    if (btnScene[i].pressed()) {
      g_scene = i;
      if (Serial) Serial.printf("[SCENE] %s\n", SCENES[g_scene].name);
    }
  }
  if (btnCycle.pressed()) {
    g_scene = (g_scene + 1) % SCENE_COUNT;
    if (Serial) Serial.printf("[SCENE] %s\n", SCENES[g_scene].name);
  }
  if (btnCycle.longPress()) {
    g_hud = !g_hud;
    if (Serial) Serial.printf("[HUD] %s\n", g_hud ? "ON" : "OFF");
  }

  // ---- Phase3: PC リンク (Wi-Fi UDP) ----
  //  LINK シーンのときだけ Wi-Fi を繋ぐ。受信ポーリングは毎ループ行う
  //  (LINK 以外ではソケットを捨てるだけ。描画には一切影響しない)。
  static int scenePrev = -1;
  if (g_scene != scenePrev) {
    if (g_scene == LINK_SCENE) g_linkNeedFull = true;   // 画面が古い -> 全画面を要求
    scenePrev = g_scene;
  }
  if (g_scene == LINK_SCENE) linkEnsure();
  linkPoll();
  linkStatsTick();

  // ---- 描画先バッファを確保 ----
  // ダブルバッファ時は「2枚とも転送中なら待つ」ので、自然に fps が律速される。
  int idx = 0;
  if (g_double) xQueueReceive(g_q_free, &idx, portMAX_DELAY);
  g_frame = g_fb[idx];
  s_fb    = (uint16_t*)g_frame->getBuffer();   // 直接描画 (Phase2) 用

  const uint32_t t = millis();

  // ---- 描画 (ここだけが CPU 仕事) ----
  const uint32_t t0 = micros();
  SCENES[g_scene].render(t);
  drawHud();
  const uint32_t t1 = micros();
  g_draw_of[idx] = t1 - t0;
  // バッファ毎の描画時間 (指数平均, alpha=1/8)。起動直後と定常で差が出ていないかを
  // 見るための診断値 (Phase2 で「起動直後だけ遅い」という現象を追った名残)。
  g_draw_ema[idx] = g_draw_ema[idx] ? (g_draw_ema[idx] * 7 + g_draw_of[idx]) / 8
                                    : g_draw_of[idx];

  if (g_double) {
    // 転送は Core0 の flushTask に丸投げして、即座に次のフレームを描き始める。
    xQueueSend(g_q_flush, &idx, portMAX_DELAY);
  } else {
    // フォールバック (同期): 描画→転送を直列に実行
    g_fb[0]->pushSprite(0, 0);
    const uint32_t t2 = micros();
    statsTick(t1 - t0, t2 - t1);
  }

#if FRAME_CAP_FPS > 0
  if (!g_double) {
    const uint32_t period = 1000 / FRAME_CAP_FPS;
    const uint32_t spent = micros() - t0;
    if (spent < period) delay((period - spent) / 1000);
  }
#endif
}
