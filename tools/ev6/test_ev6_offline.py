"""Run with Python 3.11 from the patched ab08e9d root. No hardware or network.
Tests selected original Python functions with mock messages, not the full stack.
"""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
from enum import Enum
import unittest

def nodes(path):
    src=Path("openpilot",path+".py").read_text(encoding="utf8")
    compile(src,path,"exec")
    return list(ast.walk(ast.parse(src)))

def function(path,name):
    f=next(n for n in nodes(path) if isinstance(n,ast.FunctionDef) and n.name==name)
    f.decorator_list=[]
    exec("from __future__ import annotations\n"+ast.unparse(f),globals())
    return globals()[name]

ui="selfdrive/ui/ui_state"
sp="sunnypilot/selfdrive/selfdrived/"
exec(ast.unparse(next(n for n in nodes(ui) if isinstance(n,ast.ClassDef) and n.name=="UIStatus")))
OpenpilotState=NS(preEnabled=1,overriding=2)
MADSState=NS(paused=1,overriding=2)
log=NS(SelfdriveState=NS(OpenpilotState=OpenpilotState))
UIStateSP=NS(update_status=function("selfdrive/ui/sunnypilot/ui_state","update_status"))
update=function(ui,"_update_status")
NoEntryAlert=lambda *a:a
function(sp+"events_base","wrong_car_mode_alert")
alert=function(sp+"events","mads_wrong_car_mode_alert")
control=nodes("selfdrive/controls/controlsd")
expr={ast.unparse(n.targets[0]):compile(ast.Expression(n.value),"controlsd","eval")
      for n in control if isinstance(n,ast.Assign) and ast.unparse(n.targets[0]) in ("standstill","CC.latActive")}

class SM(dict): pass
def display(active,alive=True,valid=True,car="KIA_EV6",enabled=False):
    sm=SM(selfdriveState=NS(enabled=enabled,state=0),selfdriveStateSP=NS(mads=NS(enabled=True,available=True,state=0)),
          onroadEvents=[],carControl=NS(latActive=active))
    sm.updated={"selfdriveState":True}
    sm.alive={"carControl":alive}
    sm.valid={"carControl":valid}
    sm.frame=10
    obj=NS(started=True,_started_prev=True,engaged=True,_engaged_prev=True,CP=NS(carFingerprint=car),sm=sm)
    update(obj)
    return obj.status.value

def lateral(speed,fault=False,stopped=False):
    ctx=dict(self=NS(CP=NS(minSteerSpeed=0,steerAtStandstill=False)),_lat_active=True,
             CS=NS(vEgo=speed,standstill=stopped,steerFaultTemporary=fault,steerFaultPermanent=False))
    ctx["standstill"]=eval(expr["standstill"],ctx)
    return eval(expr["CC.latActive"],ctx)

class Offline(unittest.TestCase):
    def test_logged_transitions(self):
        for speed,expected in [(0.368,True),(0.299,False),(0.301,True),(0.299,False)]:
            self.assertEqual(lateral(speed),expected)
            self.assertEqual(display(lateral(speed)),"lat_only" if expected else "override")
    def test_threshold(self):
        self.assertFalse(lateral(0.3))
    def test_fault_and_stop(self):
        self.assertFalse(lateral(2,fault=True))
        self.assertFalse(lateral(2,stopped=True))
    def test_stale(self):
        self.assertEqual(display(True,alive=False),"override")
        self.assertEqual(display(True,valid=False),"override")
    def test_scope(self):
        self.assertEqual(display(False,car="HYUNDAI_IONIQ_5"),"lat_only")
        self.assertEqual(display(True,enabled=True),"engaged")
    def test_stock(self):
        cp=NS(carFingerprint="KIA_EV6",brand="hyundai",pcmCruise=True,openpilotLongitudinalControl=False)
        self.assertEqual(alert(cp,None,None,True,0,None),("Factory ACC unavailable","Speed control not engaged"))
    def test_fallback(self):
        cp=NS(carFingerprint="KIA_EV6",brand="hyundai",pcmCruise=False,openpilotLongitudinalControl=True)
        self.assertEqual(alert(cp,None,None,True,0,None),("Enable Adaptive Cruise to Engage",))
        cp.brand="honda"
        cp.carFingerprint="HONDA_CIVIC"
        self.assertEqual(alert(cp,None,None,True,0,None),("Enable Main Switch to Engage",))
    def test_set_vs_lkas(self):
        path="sunnypilot/mads/mads"
        assignments={ast.unparse(n.targets[0]):n.value for n in nodes(path) if isinstance(n,ast.Assign)}
        env={"ButtonType":NS(accelCruise=1,resumeCruise=2,decelCruise=3,setCruise=4,lkas=5)}
        env["SET_SPEED_BUTTONS"]=eval(compile(ast.Expression(assignments["SET_SPEED_BUTTONS"]),path,"eval"),env)
        check=compile(ast.Expression(assignments["set_speed_btns_enable"]),path,"eval")
        for button,expected in [(3,True),(5,False)]:
            env["CS"]=NS(buttonEvents=[NS(type=button,pressed=True)])
            self.assertEqual(eval(check,env),expected)
    def test_alert_preserved(self):
        f=function("sunnypilot/mads/mads","get_wrong_car_mode")
        globals().update(EventName=NS(wrongCarMode=1),EventNameSP=NS(wrongCarModeAlertOnly=2))
        calls=[]
        obj=NS(events=NS(has=lambda key:key==1),replace_event=lambda old,new:calls.append((old,new)))
        f(obj,True)
        self.assertEqual(calls,[(1,2)])

if __name__=="__main__": unittest.main(verbosity=2)

