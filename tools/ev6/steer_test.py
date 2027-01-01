#!/usr/bin/env python3
"""Turns the steering wheel of the standing EV6 by 20 degrees to both sides through the parking messages, see openpilot/selfdrive/car/park_steer.py"""
import json
import os
import time

ASK_FILE, RESULT_FILE = "/dev/shm/ev6_steer_test", "/dev/shm/ev6_steer_result"


TESTS = {
  "1": ("small", "停著，左右各轉 20 度，約 6 秒", ["掛 D 或 R，煞車踩住不放"], 12),
  "2": ("full", "停著，左打到底、右打到底、回正，約 16 秒", ["掛 D 或 R，煞車踩住不放", "輪胎旁邊沒有人、沒有東西"], 30),
  "3": ("roll", "方向盤往左轉 200 度固定住，你慢慢倒車 4 公尺，它再自己回正",
        ["掛 R，先踩住煞車", "後面和兩側至少 10 公尺都是空的，車頭會往右甩", "方向盤打好以後，你再慢慢鬆煞車，時速 5 以下", "一樣你看後面，隨時可以踩煞車"], 90),
}


def main():
  print("方向盤測試，要照順序，前一個沒問題才做下一個：\n")
  for key, (_, text, _, _) in TESTS.items():
    print(f" {key}. {text}")
  choice = TESTS.get(input("\n選 1、2 或 3：").strip())
  if choice is None:
    return
  mode, text, before, wait = choice
  print(f"\n{text}\n\n先確認：")
  for i, line in enumerate([*before, "OP 沒有啟動，方向燈沒開", "手離開方向盤，不要把手或手機放進方向盤中間"], 1):
    print(f" {i}. {line}")
  print("\n要停就抓住方向盤，車子用煞車停。結束後先掛 P，再放煞車。\n")
  if input("好了就打 y 再按 Enter：").strip().lower() != "y":
    return
  if os.path.exists(RESULT_FILE):
    os.remove(RESULT_FILE)
  with open(ASK_FILE + ".new", "w") as f:
    f.write(mode)
  os.replace(ASK_FILE + ".new", ASK_FILE)
  for _ in range(wait * 10):
    time.sleep(0.1)
    if os.path.exists(RESULT_FILE):
      break
  else:
    if os.path.exists(ASK_FILE):
      os.remove(ASK_FILE)
    print("沒有回應：車子要發動、enable sunnypilot 要打開，而且要更新到新版。")
    return
  with open(RESULT_FILE) as f:
    result = json.load(f)
  print("\n結果：", result["why"])
  print(f"方向機有答應：{'有' if result.get('answered') else '沒有'}   最左 {result.get('most_left', 0):.0f} 度、最右 {-result.get('most_right', 0):.0f} 度   "
        f"故障：{'有' if result.get('fault') else '沒有'}")
  print(f"最多落後 {result.get('off', 0):.0f} 度   放掉又接回 {result.get('drops', 0)} 次   走了 {result.get('way', 0)} 公尺，最快時速 {result.get('fastest', 0)}   花了 {result.get('time', 0)} 秒")
  print("把上面這幾行拍給我，也看一下儀表有沒有亮警告燈。")


if __name__ == "__main__":
  main()
