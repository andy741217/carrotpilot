# EV6 TurnLab 離線比較
只跑電腦模擬，沒有車機接口。安裝 numpy、matplotlib。在本目錄執行 python compare.py、python -m unittest、python plot.py。圖中文字用 Noto Sans CJK。results.csv 為逐組結果。

baseline.py 是 andy741217/carrotpilot f13508dd 的 ev6_angle_servo.py 原始角度控制核心。compare.py 以同一核心比較無額外回授、位置與航向回授、接近零偏差時逐步減弱修正三個模式。每步用模擬位置、航向和方向盤狀態更新。使用簡化轉向負載、限速、摩擦、延遲及平面運動模型。沒有修改實車程式。

預設使用六個合成彎道。若要重現先前私人回放，請在本目錄放入本地 profiles.npz。此檔只包含 100 Hz 速度與 controlsState.desiredCurvature。left/right 為 8a222da6 第 16、18 段，left2 為 0e7124c0 第 4 段，right2 為 ab443b16 第 7 段，left3/right3 為 f28f6369 第 8 段。按原紀錄取 26–36、24–34、5–14、7–16、3–15、36–48 秒。部分已受駕駛介入影響。參考線是速度與目標曲率積分的假想路線，不代表車道或駕駛期望。前置 1 秒、末端 3 秒直線。共同預覽 0.30 秒，共同 Servo 延遲參考 21 幀。原版只指角度核心，未重現感知、實車 EPS、完整控制堆疊、駕駛接管與模型更新。

6 組輸入各自交叉測試 3 種延遲、負載及起始偏移。162 組重複使用相同輸入，並非獨立道路樣本。位置差採相同時刻投影到參考線法向。rms_m 為全程均方根，outside_m 與 inside_m 為兩側峰值，exit 為末端絕對誤差，last_wheel_peak_deg 為最後一秒最大絕對方向盤角，saturation_s 是模擬命令達上限的累積秒數。未測量車道淨距。
