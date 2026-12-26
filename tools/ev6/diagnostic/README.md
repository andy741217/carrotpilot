# EV6 離線診斷 V2

來自分支 ev6-diagnostic (6dc6f7b4)，隨 openpilot 一起安裝。不會自動啟動，也不參與駕駛。

停妥並切換到 Offroad，透過 SSH 執行：

```bash
bash /data/openpilot/tools/ev6/diagnostic/start.sh
```

保留 SSH 連線，手機開啟 http://<C4-IP>:8100/hda 。選取行程，每趟最多分析最後 15 段。可下載 JSON 或 CSV，也可在瀏覽器比較之前的 JSON。Ctrl+C 結束。
網頁未設登入，僅在可信任的私人網路使用。

只讀取已保存的 rlog 和 IsOffroad。離開停車狀態即停止分析。沒有 CAN 發送、故障碼清除或控制模式切換功能。
bus2 的來源及模式旗標依線組與日誌版本而異，報告僅供比對。沒有韌體紀錄無法判定 ECU 故障。
