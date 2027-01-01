#!/usr/bin/env python3
"""Turns the steering wheel of the standing EV6 by 20 degrees to both sides through the parking messages, see openpilot/selfdrive/car/park_steer.py"""
import json
import os
import time

ASK_FILE, RESULT_FILE = "/dev/shm/ev6_steer_test", "/dev/shm/ev6_steer_result"


def main():
  print("方向盤測試：車子停著，方向盤會左右各轉約 20 度，大約 6 秒。\n")
  print("先確認：\n 1. 空曠的地方，掛 P 或 D，煞車踩住不放\n 2. OP 沒有啟動，方向燈沒開\n 3. 手離開方向盤，方向盤上沒有東西\n")
  print("要停就放開煞車，或抓住方向盤。\n")
  if input("好了就打 y 再按 Enter：").strip().lower() != "y":
    return
  if os.path.exists(RESULT_FILE):
    os.remove(RESULT_FILE)
  with open(ASK_FILE, "w") as f:
    f.write("1")
  for _ in range(120):
    time.sleep(0.1)
    if os.path.exists(RESULT_FILE):
      break
  else:
    if os.path.exists(ASK_FILE):
      os.remove(ASK_FILE)
    print("沒有回應：車子要發動，而且要更新到新版。")
    return
  with open(RESULT_FILE) as f:
    result = json.load(f)
  print("\n結果：", result["why"])
  print(f"方向機有答應：{'有' if result.get('answered') else '沒有'}   轉了：左 {result.get('most_left', 0) - result.get('start', 0):.0f} 度、"
        f"右 {result.get('start', 0) - result.get('most_right', 0):.0f} 度   故障：{'有' if result.get('fault') else '沒有'}")
  print("把上面這幾行拍給我，也看一下儀表有沒有亮警告燈。")


if __name__ == "__main__":
  main()
