# EV6 雷達研究 V2

測試分支在 EV6 行車時自動訂閱 can。只供資料研究，不能用來判斷變換車道是否安全。完全不需要啟動顯示工具。

* 每五分鐘一份 /data/ev6_radar/ev6_v2_*.csv.gz。每秒檢查舊版和新版檔案合計約 512 MiB 的上限與 3 GiB 可用空間，下次檢查時暫停，不自動刪檔。
* 在資料夾建立 PAUSE 空檔可暫停，移走該檔可恢復。停車等行車程序停止後才複製檔案。跨開機請分資料夾保存，mono_ns 為單次開機時間軸。
* 乘客可用 SSH 查看 0x180 系列實驗數值。駕駛行駛中請勿操作。

```sh
cd /data/openpilot
PYTHONPATH=/data/openpilot python3 openpilot/system/manager/ev6_research/view.py
```

電腦上執行 python3 view.py 資料夾名稱 可從同一次開機的完整壓縮檔輸出 windows.csv，覆寫同名匯出檔。保留各事件前後五秒內已有的所有樣本。NEAR_ZERO 表示品質非零、同物件編號在 200 ms 內從 X > 0.2 進入 X ≤ 0.2 m。編號可能重用或反覆跨界。BCW_CHANGE 包含狀態變化和首次非零狀態。兩者均不保證有後車。

Bus 1 的 0x180–184 每包兩列，X、Y、Vx 依原始 DBC。0x1B6–1B9、0x1FB 試套相同格式，所有欄位都未驗證。0x210–21F 兩列為前雷達對照。未篩除空槽，hex 會重複。0x241–24F、0x279–287 為 24 bytes，從 bit 64 同時計算 u11 到 u14，guess11_m 排除 2047。其他組保留原始資料。Bus 0 0x1BA 和 Bus 2 0x1A0 分別用於盲點與 ACC 對照。

四份 DBC 單獨載入，僅用於 Bus 1，不要替換正式 DBC。signed13、signed14、offset、direction 分別測試二補數、位移與符號旗標。direction 的正負由 decoder.py 套用，DBC 僅提供大小與旗標。24 bytes 系列分別保存 13、14、12、11 位原始欄位。負值本身無法證明後車存在。

開發驗證可執行 python3 check.py（需 cantools）。python3 make_dbc.py 可重新產生四份 DBC。

## 後角雷達研究畫面

0x241–24F 與 0x279–287 暫列前角候選，只留在背景作對照。左右來源尚未確定。

L/R Vx 以車頭為 X 零點，顯示 corner180 中 X 在 0 至 0.2 m、橫向距離在 1.4 至 4.5 m 的側方目標。各側選橫向最近的一筆。正值表示相對本車往前，負值表示相對往後，單位 m/s。雙橫線表示沒有符合條件的資料，不代表安全。

RX 為 Bus 1 過去 250 ms 收到的不同 32-byte ID 數量。三組分別是 0x1B6–1B9、0x1FB、0x2BB–2BE。來源尚未確認，不能解讀為車輛數。後車座標仍待驗證。
