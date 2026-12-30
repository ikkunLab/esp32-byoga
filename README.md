# esp32-byoga

![AI Collaborative](https://img.shields.io/badge/Developed%20with-AI%20Collaboration-purple?style=flat-square&logo=openai)

ESP32-S3 + ST7789 (240x240) の超高速描画エンジン。
最終形は「PC の RAM / VRAM 消費を 240x240 の生バイナリ (RGB565) に変換して
Wi-Fi (UDP) か USB で垂れ流し、手元の液晶を物理インジケーター化する」プロジェクト。

## フェーズ

| フェーズ | 内容 | 状態 |
|---|---|---|
| **1. 描画エンジン** | 内部 SRAM にフルフレームバッファ 2枚 + SPI DMA + Core0 転送タスクで 86fps | **完了 (実機確認済み)** |
| 2. 幾何学演算 | シーンを全部 8ms 以下に + 点群を増やしてリッチ化 | **完了 (実機計測済み)** |
| 3. PC 連携 | PC 側の RAM/VRAM を RGB565 化して UDP/USB 転送 | 未着手 (解像度・色深度・fps の相談から) |

## 配線

`board/README.md` と同じ。実機の配線は以下を想定。

| 機能 | ESP32-S3 | 備考 |
|---|---|---|
| TFT SCLK | GPIO 4 | SPI クロック |
| TFT MOSI | GPIO 5 | SPI データ |
| TFT RST | GPIO 6 | リセット |
| TFT DC | GPIO 7 | コマンド/データ切替 |
| TFT CS | GPIO 8 | チップセレクト |
| TFT BLK | 3.3V | バックライト直結 |
| Button 1〜5 | GPIO 15, 16, 17, 18, 21 | 内部プルアップ / 押下で GND |

> 注意 (未解決): ボタンの GPIO 番号は 2 つのプロジェクトで**逆順に書かれている**。
> こちらのファーム (`PIN_BTN1..5 = 15,16,17,18,21`) は `board/説明書.md` の表と一致し、
> `board/README.md` の表 (`Button1=21 … Button5=15`) とはラベルが逆になる。
> 実機で「BTN1 = PLASMA」が期待通りなら現状が正しい。決めるまでどちらも直さないこと。
> また `board/説明書.md` の表示ピン (SCL12/SDA11/RST10/DC9) は古い。実機は GPIO 4〜8。

## ビルド / 書き込み

内蔵USB(USB-JTAG)でシリアル出力を見るため `CDCOnBoot=cdc` を付ける。
(ボード既定は `CDCOnBoot=Disabled` で、その場合 `Serial` は UART0 (GPIO43/44) に出る)

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc .
arduino-cli upload  --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc -p COM<番号> .
arduino-cli monitor -p COM<番号> -c baudrate=115200
```

- ポートは挿すたびに変わる。`arduino-cli board list` で確認する（ESP32-S3 内蔵USB は `VID_303A`）。
- `PermissionError(13)` で開けない場合は**別のポート番号**を掴んでいるか、シリアルモニタが開いたまま。
- 追加のビルドフラグは不要。最適化はソース内の `FAST` マクロでスケッチ側から指定している。

## 操作

| 操作 | 動作 |
|---|---|
| **BTN1** | PLASMA |
| **BTN2** | WIREFRAME |
| **BTN3** | WAVE |
| **BTN4** | KALEIDO |
| **BTN5** | 次のシーンへ巡回 (BARS → MESH もここから) |
| **BTN5 長押し** | HUD 表示 ON / OFF |

### シリアルコマンド (画面を見なくても計測できるように)

| キー | 動作 |
|---|---|
| `1`〜`6` | そのシーンへ切替 (1=PLASMA 2=WIREFRAME 3=WAVE 4=KALEIDO 5=BARS 6=MESH) |
| `n` | 次のシーン |
| `h` | HUD ON / OFF (HUD のコストは約 1.5ms) |
| `c` | 色の自己検証 (`[COLORTEST]`) を実行 |
| `i` | 現在のシーン / HUD / ヒープを表示 |

毎秒 1 行の統計が出る。

```
[STAT] 86.1 fps | draw 7.39 ms | spi 11.58 ms | d0 7.38 d1 7.39 | frames 87 | heap 105896 | 240MHz
```

`draw` = CPU 描画時間 (画面全体 + HUD)、`spi` = DMA 転送時間、
`d0`/`d1` = フレームバッファ 0/1 それぞれの描画時間の指数平均 (偏りが無いかの確認用)。

## 画面上の HUD

`123fps d2.1m s11.6m` = fps / 描画(CPU)時間 / SPI DMA 転送時間。シリアルにも毎秒出力。

## 実測結果 (Phase2 後 / ESP32-S3 240MHz / 1.54" ST7789 240x240 / SPI 80MHz)

`1000 / 11.58ms = 86.4 fps` がこの構成の上限で、全シーンがそこに張り付いている。
draw は HUD 込み / HUD 抜きの両方を示す。

| シーン | draw (HUD 込み) | draw (HUD 抜き) | fps | 内容 |
|---|---|---|---|---|
| PLASMA | **7.4 ms** | 5.8 ms | 86.1 | 240x240 全画素テーブル合成 (sin 3項 + 放射) |
| WIREFRAME | 2.7 ms | 1.2 ms | 86.1 | 回転立方体 + 星 60 |
| WAVE | 6.9 ms | 5.4 ms | 86.1 | 48x48 = 2304 ドット (r1〜3) |
| KALEIDO | 5.6 ms | 4.1 ms | 86.1 | 20 アーム x 4 ミラー + リング 3 |
| BARS | 3.0 ms | 1.6 ms | 86.2 | カラーバー + グラデーション |
| MESH | 3.4 ms | 1.9 ms | 86.1 | 64x32 = 2048 点の 3D トーラス |

Phase1 からの改善:

| シーン | Phase1 draw | Phase2 draw | 備考 |
|---|---|---|---|
| PLASMA | 9.18 ms | 7.39 ms | 直接書き込み + 内ループ書き換え + `-O3` |
| WAVE | **10.38 ms (76.5fps)** | 6.90 ms (86.1fps) | 1600 fillCircle → 2304 fbDisk。fps 低下が解消 |
| KALEIDO | 3.47 ms | 5.61 ms | 12 → 20 アームに増やした分 (情報量優先) |
| MESH / BARS | (無し) | 3.4 / 3.0 ms | 新規シーン (MESH は 2048 点) |

## わかったこと (Phase2)

### 1. 効いたのは「ESP-DSP のベクトル演算」ではなく「メモリアクセスの削減」と `-O3`

- **ESP-DSP は S3 では効かない**。`dsps_add_f32` / `dsps_mul_f32` には `_ansi` と
  `_ae32` (初代 ESP32 用) しか無く、**ESP32-S3 (`aes3`) 用のベクトル実装が存在しない**ため
  スカラーの ANSI C にフォールバックする。S3 で `aes3` 実装があるのは dotprod / matmul /
  s16・s8 の add・sub・mul / FFT / biquad / FIR などで、**f32 の加減乗算は対象外**。
  → Phase3 で音声解析をするなら FFT は使える。今回の描画には使えない。
- **1 画素あたりのテーブル参照 1 回が約 5〜6 サイクル**かかる。240x240 = 57,600 画素で
  参照 1 回あたり約 1.4ms。PLASMA のコストはこの参照回数でほぼ決まる。
  実測 (同一の式で参照回数だけ変えた場合, DMA 並行):
  - 参照 4 回 (PLASMA 旧): 7.61 ms
  - 参照 3 回 (`x+y` の項を削る): 5.09 ms
  - 参照 0 回 (書き込みのみ): 0.49 ms  ← ストアだけなら 8ns/画素
- **手で 4 画素展開しても速くならない** (レジスタが足りずスピルする)。
  連続値の sin を 32bit ロード 1 回で取る「位相つき複製テーブル」も効果は誤差レベル
  (ただし**画素は完全に同一**になることはハッシュで確認済み)。
- **効いたのはコンパイラの最適化レベル**。Arduino 既定の `-Os` はループ内の独立なロードを
  並べ替えず、上の「5〜6 サイクル」がそのまま露出する。同じ式のまま `-O3` にすると

  | | `-Os` | `-O3` |
  |---|---|---|
  | 240x240 PLASMA (4 参照) | 7.61 ms | **5.83 ms** |

  出力画素は `-O3` でも完全に一致する (FNV-1a ハッシュで確認)。
  そこでスケッチ内でホットな関数だけ `__attribute__((optimize("O3")))` (= `FAST` マクロ)
  を付けている。ビルドコマンドは変えなくてよい。

### 2. DMA と CPU の SRAM 帯域の食い合いは、Phase1 で見たほど支配的ではない

Phase1 では PLASMA が単一バッファ 2.28ms → 並行時 4.87ms と倍以上になったため
「帯域の食い合い」が主因と考えていたが、Phase2 の計測では
**DMA 並行時と停止時の差はほぼゼロ** (例: 5.83ms vs 5.82ms) だった。
Phase1 の差は「1 フレームの描画時間が転送時間に近づくと待ちが入る」ことと、
当時の内ループが別物だったことの合わせ技と思われる。
転送 11.58ms に対して描画が 7.4ms 以下なら、両者は素直に並行する。

### 3. 起動直後だけ遅い現象は再現しなくなった

Phase1 のビルドで「リセット後 30 秒以上 PLASMA が 9.2ms、シーンを切り替えると 2.8ms に
なって以後ずっと速い」という現象が出ていた。現在のビルドでは電源投入直後から
`d0`/`d1` が等しく一定 (7.38/7.39) で、再現しない。再発検知用に `d0`/`d1`/`240MHz` を
`[STAT]` に残してある。

## チューニング

`esp32-byoga.ino` 冒頭の define で調整する。

| define | 既定 | 意味 |
|---|---|---|
| `TFT_SPI_HZ` | 80MHz | 表示が崩れる固体は 40MHz に落とす |
| `TFT_ROTATION` | 0 | 画面の向き 0〜3 |
| `TFT_INVERT` | true | 色がネガ反転するなら false |
| `TFT_RGB_ORDER` | false | 赤と青が入れ替わるなら true |
| `FRAME_CAP_FPS` | 0 | 0 = 上限なし。同期モード時のみ効く |
| `WAVE_GRID` | 48 | WAVE のドット格子 (48x48 = 2304 ドット)。ドット 1 個あたり約 2µs |
| `WAVE_MAX_R` | 3 | WAVE のドット最大半径 (テーブルの都合で 3 が上限) |
| `MESH_NU` / `MESH_NV` | 64 / 32 | MESH の点群 (2048 点)。1 点あたり約 1µs |

## 設計メモ

- フレームバッファは `LGFX_Sprite` を **内部 SRAM の DMA 可能領域** に **2枚**
  (115,200 x 2 = 230,400 byte) 確保する (`setPsram(false)`)。
  PSRAM に置くと `pushSprite()` が DMA を使わないため遅くなる。
- **Core1 (loopTask)**: 空きバッファを `g_q_free` から受け取り、`g_frame` に描いて
  `g_q_flush` へ渡す。**Core0 (flushTask)**: `g_q_flush` から受け取ったバッファを
  `pushSprite()` で DMA 転送し、終わったら `g_q_free` に返す。
  この2本のキューが二重バッファの排他制御を兼ねている。
- 転送は 115,200 byte を 1 回の SPI DMA で送る。80MHz で 11.5ms
  → `1000 / 11.5 ≒ 86fps` が上限。**現行はこの上限に張り付いている**。
- 内部 SRAM が足りず 2枚目が確保できない場合は自動で単一バッファの同期モードに落ちる
  (起動ログに `framebuffer 1/2` と出る)。

### Phase2 の描画パス

- `LGFX_Sprite` の 16bpp 内部形式は **`rgb565_2Byte` = バイトスワップ済み rgb565**。
  `s_pal[]` (LovyanGFX API 用のネイティブ rgb565) とは別に
  **`s_palS[]` (スワップ済み)** を持ち、生バッファへ直接書く経路はこちらを使う。
  `s_fb = g_frame->getBuffer()` を `uint16_t*` として扱う。
  この 2 つが一致することは `c` コマンド (`[COLORTEST] OK`) で毎回検証している。
- 直接書き込み用ヘルパ `fbPixel` / `fbDisk` / `fbLine` / `fbCircle` を持つ。
  特に `fbDisk` は 1 ドットを行スパンでまとめて塗るので、`fillCircle` より
  クリップ判定と塗り重ねが少ない。
- 生バッファへ書くときは `-O3` (`FAST`) を付ける。付けないとテーブル参照の
  レイテンシが露出して 2〜3 割遅くなる。

---

## 🤖 AI Collaboration

このプロジェクトは **人間（いっくん）× AI（Nemotron 3 Ultra / OpenCode）** の協働で開発されました。

- **アーキテクチャ設計・最適化判断・実装**: 人間
- **コード生成・リファクタ・ドキュメント整理・デバッグ補助**: AI
- **計測・検証・数値解析**: 実機での実測値を人間が取得、AI が整理・分析

> 「手を動かすのは人間、整理・言語化・雑務は AI」という役割分担で、Phase2 までを短期間で完遂しました。

---

## 📄 License

MIT License — 詳細は [`LICENSE`](LICENSE) を参照（未作成の場合は追予定）。
