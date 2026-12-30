# EV6 ESCC 周圍車輛訊息分析

這個目錄提供獨立的讀取工具。需要時手動執行，車機開機不會自動執行。工具不會送出 CAN 訊息、更新韌體或更改車輛控制。EV6_read.dbc 只供離線研究，不要替換車機 DBC。

## 執行

從專案根目錄執行。每次建立新的輸出目錄，若 --out 指定的目錄已存在就停止。省略 --out 時使用 EV6_日期_時間。建議將紀錄和輸出放在儲存庫外。

```bash
python3 -m unittest tools.ev6.escc_1ea.test_ev6_read
python3 -m tools.ev6.escc_1ea.ev6_read rlog /path/to/rlog.zst
python3 -m tools.ev6.escc_1ea.ev6_read csv /path/to/frames.csv.gz
```

測試與 CSV 讀取僅需要 Python 3.10 以上。rlog 模式使用已建置的 openpilot Python 環境，也可以安裝 pycapnp 並指定 --schema /path/to/log.capnp 及相容的匯入檔。讀取 .zst 需要 zstandard。一次解壓一個分段到記憶體。時間以該段第一個事件為基準。

CSV 輸入欄位為 `t_s,source,bus,id,data`。時間單位為秒，source 接受 can、sendcan、passive 或 red_usb。ID 用十進位或以 0x 開頭的十六進位，data 是十六進位字串。只保留 Bus 0、1、2 上支援的訊息，排除傳送回報及拒絕旗標。單一檔案請使用同一個時間基準。

## 判讀

- **summary.csv** 依來源、Bus 和 CAN ID 列出筆數、長度不符、CRC 失敗、可見圖示、非空物件數，以及 0x1EA 的 counter 跳號和變動位元。位元從第 0 個 byte 最低位開始編號，忽略前 3 bytes 的 CRC 和 counter。
- **frames.csv.gz** 保留長度相符的原始資料與 CRC 結果，可供重讀。其餘三張表只列出 CRC 驗證通過的封包。
- **display.csv.gz** 解析 32-byte 0x1EA 的 LF、RF、LR、RR。狀態 0 無圖示，1 灰色，2 或 3 白色，4 隱藏，5 到 7 仍未確認。無可見狀態時距離留白。後方縱距和橫距的編碼上限分別是 25.5 m 和 6.3 m，雷達探測範圍另需驗證。
- **objects.csv.gz** 解析 24-byte 0x241–0x24F 及 0x279–0x287。X 正值朝前，Y 正值朝左，VX、VY 為相對速度。沿用此分支的空欄位判定，排除 X 大於等於 204 m 的項目。兩組資料可能重疊，ID 也可能重複使用。工具保留各筆原始回報，尚未做跨組追蹤。
- **context.csv.gz** 記錄 0x1BA 左右盲點指示、0x1E0 HDA 設定及狀態、0x1A0 ACC 模式和前車欄位。ACC 距離可能是無目標保留值。

先比對相同時段下的 can 接收資料和 sendcan 發送請求。sendcan 不能單獨證明原廠 ADAS 判斷或儀表顯示。對照物件的座標和速度連續性時，記得考慮原點、時間差、可能的物件交接及顯示濾波。

## 選用的紅熊 USB 接收

使用獨立電腦、外接 Red Panda、可用的 USB 資料連線和 libusb。建議先在台架測試，若接車則保持停妥且不啟用輔助駕駛。不要與 pandad 或其他讀取程式共用同一台 Panda。若無法確認硬體與線組，先用離線模式。

```bash
python3 -m pip install libusb1
python3 -m tools.ev6.escc_1ea.ev6_read usb --seconds 60
```

接收器只使用 USB IN 查詢和接收，會消耗裝置接收佇列。檢查單一外接紅熊的型號和封包格式，無法單靠這些檢查確認裝置已安裝 ESCC 韌體。前 2 秒用於跳過先前累積的資料。每批封包使用同一主機接收時間，並非硬體時間戳。遇到 overflow 或跳號時，標記可能遺失的區間。此模式僅以模擬 USB 封包測試過，仍待實機驗證。

[panda-escc-test 4bebb8fa](https://github.com/andy741217/carrotpilot/blob/4bebb8fa5dc78aea758636edfba1e17bd1528d48/board/escc_canfd_core.h) 定義外接紅熊 Bus 2 朝 ADAS ECU，Bus 0 朝車身，Bus 1 監聽 A-CAN。實際可見的訊息取決於線組與繼電器狀態。紅熊和 C4 內建 Panda 的 Bus 編號分開判讀。分流前兩側可能看到相同資料。若比較不同記錄器，利用一連串相同 ID、counter 和完整內容的訊息對齊時間。

DBC 研究子集取自 [Hyundai CAN-FD](https://github.com/andy741217/opendbc/blob/a9d730b921bfb7b2b12e7a1e49009cc7a47cc48e/opendbc/dbc/hyundai_canfd_generated_carrot.dbc) 及 [後方物件清單](https://github.com/andy741217/opendbc/blob/a9d730b921bfb7b2b12e7a1e49009cc7a47cc48e/opendbc/dbc/hyundai_canfd_rear_scan.dbc)。部分範圍依欄位可表示的值整理。授權見 LICENSE-opendbc.txt。
