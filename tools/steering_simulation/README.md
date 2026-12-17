# 離線轉向響應模擬

此工具使用合成場景與假設車輛參數，比較兩種目標濾波延遲。兩組使用相同的簡化致動器限制。工具不連線車輛，不會控制 CAN，也不會修改 openpilot 或 Panda。

## 執行

需要 Python 3.10 以上，無額外套件。

```sh
python3 tools/steering_simulation/test_simulate.py
python3 tools/steering_simulation/simulate.py --output steering-simulation-results
```

開啟 `steering-simulation-results/report.html` 查看左彎、右彎、低速與 S 彎。`metrics.json` 包含假設參數與指標。

## 限制

這是開迴路的單軌車輛模型，包含平滑飽和輪胎力與簡化方向盤響應。參數未依 Kia EV6 或 EPS 校準，沒有駕駛接管、Panda、真實路面與完整輪胎特性。較短延遲可能改善曲率追蹤，也可能增加橫向位置誤差。結果不能作為實車設定或安全限值。

模型參考 [車輛單軌動態模型論文](https://www.mdpi.com/2079-9292/11/5/2589)。
