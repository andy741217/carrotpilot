# 紅熊 ESCC（red panda）

把一台 red panda 接在 **ADAS 控制器（ADAS Driving ECU，以下稱 DRV）前面**，讓 openpilot 控制轉向和速度，同時**原車 DRV 全程保持開機，AEB 不關閉**。

> **個人測試專案。** 只在一台 2022 Kia EV6（歐規、CAN-FD、HDA2 硬體）上試過，不保證適用其他車。
> 這會影響轉向、速度和儀表顯示。駕駛人必須隨時手扶方向盤、準備自己接手。

## 韌體版本

原始碼相同，編譯選項不同，都在 `board/obj/`：

| 檔案 | 用途 | 狀態 |
|---|---|---|
| `escc_h7.bin.signed` | 平常使用的 ESCC，由紅熊顯示旁車 | 實車使用中（平常版在 `panda-KSDV1` 分支） |
| `escc_nav_h7.bin.signed` | 加上「假高速公路」讓 HDA 亮起來。旁車由紅熊顯示，紅熊沒看到的用 DRV 的 | 測試中 |
| `cluster_h7.bin.signed` | 不需要 openpilot，只在儀表顯示旁車 | 實車試過 |

`panda_h7.bin.signed` 是一般 panda 韌體，**不是 ESCC**。

## 接線

| 紅熊的 bus | 接到 |
|---|---|
| 0 | 車子這一側的 E-CAN |
| 1 | A-CAN（雷達、鏡頭） |
| 2 | DRV 那一側的 E-CAN |

C4 另外用一組線束接在前鏡頭。它啟動時會問紅熊在不在，有回答才由 openpilot 控制速度。

## 運作方式

**擋下 DRV 的五種訊息，只在 openpilot 正在送同一種的時候：**

| 訊息 | 內容 | openpilot 停多久就還給 DRV |
|---|---|---|
| `0x12A` | 轉向 | 60 ms |
| `0x1A0` | 速度、前車 | 100 ms |
| `0x1E0` | LFA／HDA 圖示 | 250 ms |
| `0x1EA` | 旁車、車道顯示 | 250 ms |
| `0x200` | 跟車距離設定 | 250 ms |

其他訊息全部照樣通過。**`0x160`（AEB）、`0x1DA`、`0x345` 永遠不擋。**

**安全設計**
- openpilot 停止後，轉向和速度要等 **DRV 自己沒有在要求**時才會還給它，車子不會突然自己加速或轉向。
- 兩側都有訊號 2 秒後才切換繼電器。訊號中斷 0.5 秒、線束脫落、永久故障或斷電時，繼電器會回到原車直通。
- openpilot 轉向時，會修改送往 DRV 的 `0xEA` 其中一個位元（`LKA_ACTIVE`）。不改的話，DRV 約 0.14 秒後會判定故障，連 AEB 一起關閉。

## 儀表旁車

四格：左前、右前、左後、右後。紅熊把角雷達、前雷達（`0x210`–`0x21F`）和原廠鏡頭看到的合成同一份，追蹤每個目標，一種漏掉時由另一種補上，只顯示確定有在行駛的車，**略過對向車和路邊停車**。只影響顯示，不影響控車。程式在 `board/cluster_cars.h`。

DRV 自己有報、而且有距離的車，紅熊不會改。

## 假高速公路（只有 `escc_nav` 版本）

DRV 只有在導航說「這是高速公路」時才會開 HDA，而歐規車機沒有台灣地圖，不會送出道路資料。紅熊因此自己編一條路給 DRV。程式在 `board/nav_highway.h`。

**HDA 要亮，這些條件要同時成立：**
1. DRV 自己的巡航開著。openpilot 開著、時速 15 以上、DRV 的巡航還沒開時，紅熊會替它按一次巡航鈕（`0x1CF`，只有 DRV 聽得到）。每次開 openpilot 最多試 3 次
2. DRV 自己的 **LFA** 開著。時速 20 以上、LFA 沒亮時，紅熊每 2 秒按一次，亮了就停
3. 導航說是高速公路，而且 **`0x4B8` 的 `Country_OptADAS` = 1**

第 3 點是實測找到的：同樣的假地圖，這一格填 0 不亮；換成 1 後 0.3 秒內 HDA 就啟動，當時是一般道路、時速約 32。

| 送給 DRV 的訊息 | 內容 |
|---|---|
| `0x4A3` | 高速公路、限速 100、國家碼 276（德國） |
| `0x4B4` | 在這條路上的位置，跟著車速前進，約 8.2 公里後從 0 重新算 |
| `0x4B8` | 地圖資料，`Country_OptADAS` = 1 |
| `0x4B9`、`0x4C1` | 路段：高速公路、3 線道 |
| `0x4BA` | 沒有彎道，避免 DRV 自己為彎道減速 |
| `0x4BF` | 路徑起點 |

- **只有 openpilot 同時在送轉向和速度時才送。** openpilot 一停，就改回一般道路，避免原車在市區以為自己在高速公路。
- `0x4C1` 和 `0x4BF` 的內容是推測的，沒有實車錄到的資料對照，也還不確定是不是必要。
- HDA 亮了，**轉向和速度仍然是 openpilot 在控**，不會因此有原車的自動變換車道。
- 時速低時，DRV 會要求儀表隱藏旁車，由紅熊補上。
- 同一格同時有 DRV 和紅熊的車時，顯示紅熊的（位置較穩），DRV 看到更近的車才用 DRV 的。兩邊換手時圖示用滑的，換成另一台車要先穩定 0.35 秒。
- 旁車切進本車道時，圖示會留到 openpilot 把它顯示成前車為止，最多 1.5 秒。

## 看狀態

紅熊會用車上沒人使用的 29 位元位址，把 DRV 的狀態送到車子側的 E-CAN，rlog 會錄到：

| 位址 | 內容 | 頻率 |
|---|---|---|
| `0x18DAF1E6` | LFA、HDA、巡航、按了幾次 LFA、旁車 | 2 Hz |
| `0x18DAF1E7` | 被擋下的 `0x12A`：DRV 自己想打多少方向盤 | 20 Hz |
| `0x18DAF1E8` | 被擋下的 `0x1A0`：DRV 想加速多少、它看到的前車 | 10 Hz |
| `0x18DAF1E9` | 被擋下的 `0x1E0` | 5 Hz |
| `0x18DAF1EA` | DRV 原本的 `0x1EA`，紅熊改之前的旁車 | 20 Hz |

openpilot 分支 `KSDV1` 的手機頁面（`http://<C4 的 IP>:8099`）左上角會顯示這些資料。儀表上的 HDA 圖示也照 `0x18DAF1E6` 顯示 DRV 真正的 HDA，最多慢半秒。沒有這個訊息的韌體，圖示只代表 openpilot 在控速度。

DRV 的轉向和加減速只是它「想怎麼做」。車子由 openpilot 控制，所以只有入彎那一刻適合拿來比較。

## 編譯和刷機

需要 `opendbc` 的 `KSDV1` 分支（[andy741217/opendbc](https://github.com/andy741217/opendbc)）在 Python 路徑裡。

```bash
scons -j8
```

刷機時**線束先拔掉，紅熊只插 USB 到電腦**，電腦上不要接其他 panda：

```bash
python3 -c "from panda import Panda; Panda().flash('board/obj/escc_nav_h7.bin.signed')"
```

- **不要用 `board/flash.py`**，它會刷成一般 panda 韌體。
- **不要把紅熊用 USB 接到 C4**，C4 可能會換掉它的韌體。

刷好裝回車上，先在 P 檔確認沒有 AEB、前鏡頭或 ADAS 故障燈。有故障燈就不要開，刷回 `panda-KSDV1` 的 `escc_h7`。

## 測試

```bash
pytest tests/usbprotocol/test_escc.py tests/usbprotocol/test_nav_highway.py tests/usbprotocol/test_cluster_cars.py
```

這些測試只檢查程式邏輯，不能代替實車確認。

## 檔案

| 檔案 | 內容 |
|---|---|
| `board/escc_canfd_core.h` | 擋下或放行的判斷 |
| `board/escc.h` | 啟動、停止、繼電器、收發訊息 |
| `board/cluster_cars.h` | 旁車追蹤和顯示 |
| `board/nav_highway.h` | 假高速公路、按 LFA、狀態回報 |

## 參考

- [commaai/panda](https://github.com/commaai/panda)：本專案的基礎
- [sunnypilot/opendbc](https://github.com/sunnypilot/opendbc)：導航訊息的欄位定義，以及「每條路都當高速公路、幫 DRV 按 LFA」的做法
