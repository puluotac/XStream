"""Offline tests. Run with the original kohzu directory on PYTHONPATH for Tk."""
import csv
import json
import os
import threading
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from test_link import Stage, Peer
from xstream_link import scan, execute, manual, sole_scanner
from scan_support import set_zero, read_offset, move_edge, planned_range, tune, Report, manual_plan
from scan_support import load_record_path, save_record_path, prepare_record_path, load_object, export_records


class Fake(Stage):
    def __init__(self):
        super().__init__()
        self.offset = 0
        self.soft = None
        self.ready = True
        self.commands = []
        self.speeds = []
        self.sys = {8:0,21:0,99:1}

    def profile(self,speed):
        return 10-self.offset,76229-self.offset

    def query(self,cmd):
        self.commands.append(cmd)
        if cmd.startswith("FRP1/1/"):
            self.limit = 2 if cmd.endswith("0") else 1
            self.pos = (76239 if self.limit==2 else 0)-self.offset
        if cmd.startswith("RSY"):
            return [cmd.split("/")[1],str(self.sys[int(cmd.split("/")[1])])]
        if cmd.startswith("WSY"):
            _,key,value=cmd.split("/")
            self.sys[int(key)]=int(value)
        if cmd == "WRP1/0":
            self.pos=0
        return []

    def move(self,speed,delta):
        self.speeds.append(speed)
        self.limit=0
        super().move(speed,delta)

    def close(self):
        pass


class Stop(threading.Event):
    def wait(self,timeout):
        return self.is_set()


class Restore(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder=Path(tmp.name)
        here = patch("xstream_link.HERE",self.folder/"kohzu")
        here.start()
        self.addCleanup(here.stop)
        self.stage=Fake()
        self.peer=Peer(self.stage,self.folder)
        self.stop=Stop()
        self.p=dict(count=2,step=.026,start=1.,linked=True,speed=1,settle=.2,repeat=True,
                    fine=True,tol=2,do_return=True)
        self.offset=self.folder/"abs_offset.json"
        self.offset.write_text('{"offset_pulses":0}')
        self.events=[]
        self.notify=lambda *a:self.events.append(a)
        sock = patch("socket.create_connection",side_effect=AssertionError("offline only"))
        sock.start()
        self.addCleanup(sock.stop)

    def test_zero_while_preserving_absolute(self):
        self.stage.soft=(-4000,7000)
        n,reading=set_zero(self.stage,self.stage.read(),self.offset)
        self.assertEqual((n,reading[0],read_offset(self.offset)),(1000,0,1000))
        self.assertEqual(self.stage.commands[:2],["WRE1/0","WRP1/0"])
        self.assertEqual((self.stage.sys[15],self.stage.sys[14]),(-5000,6000))
        self.assertFalse(self.stage.moved)
        self.stage.offset=n
        self.stage.pos=-20
        self.assertEqual(set_zero(self.stage,self.stage.read(),self.offset)[0],980)

    def test_failed_zero_is_interlocked(self):
        with patch.object(self.stage,"query",side_effect=[[],TimeoutError()]):
            with self.assertRaisesRegex(RuntimeError,"未完整确认"):
                set_zero(self.stage,self.stage.read(),self.offset)
        with self.assertRaisesRegex(RuntimeError,"上次清零"):
            read_offset(self.offset)

    def test_relative_coordinates(self):
        self.stage.offset=1250
        self.stage.pos=0
        execute(self.stage,self.peer,dict(self.p,start=0,step=-.026),self.notify,self.notify,delay=lambda _:None)
        self.assertEqual([m["rdp"] for m in self.peer.events],[1250,1224,1198]*2)
        self.assertEqual([m["rawRde"] for m in self.peer.events],[0,-520,-1040]*2)
        self.assertEqual(self.stage.pos,0)
        self.assertEqual(self.stage.moved[:2],[-1,0])
        with self.assertRaises(RuntimeError):
            execute(self.stage,self.peer,dict(self.p,start=0,step=-.63),self.notify,self.notify)

    def test_edges_and_return(self):
        with patch("scan_support.time.sleep"):
            for cw in (True,False):
                result=move_edge(self.stage,cw,self.stage.read(),self.stop,lambda r:None)
                self.assertEqual(result[2][3],2 if cw else 1)
                self.assertEqual(self.stage.commands[-2:],["FRP1/1/"+str(int(not cw)),"STP1/0"])
        with patch("xstream_link.Aries",return_value=self.stage),patch("xstream_link.HERE",self.folder/"test"):
            manual(dict(action="start",speed=1,expected_start=0,offset=0,target=1000),self.stop,self.notify)
            self.assertEqual(self.stage.pos,1000)

    def test_cancel_blocks_edge(self):
        self.stop.set()
        with self.assertRaises(RuntimeError):
            move_edge(self.stage,True,self.stage.read(),self.stop,lambda r:None)
        self.assertFalse(any(c.startswith("FRP") for c in self.stage.commands))

    def run_manual(self,action,target=None,**updates):
        p=dict(action=action,expected_start=self.stage.pos,offset=self.stage.offset,speed=1,target=target)
        p.update(updates)
        with patch("xstream_link.Aries",return_value=self.stage),patch("xstream_link.HERE",self.folder/"test"):
            manual(p,self.stop,self.notify)

    def test_actual_ccw_readings(self):
        self.stage.pos,self.stage.limit,self.stage.drift,self.stage.feedback=-12,1,-2,0
        self.assertEqual(self.stage.read()[:2],(-12,-242))
        original=self.stage.move
        def move(speed,delta):
            original(speed,delta)
            self.stage.feedback=1
        self.stage.move=move
        self.run_manual("relative",988,release=50)
        self.assertEqual(self.stage.moved,[38,988])
        self.assertEqual(self.stage.speeds,[0,1])
        self.assertFalse(self.peer.events)

    def test_cw_exit_with_offset(self):
        self.stage.offset=1500
        self.stage.pos,self.stage.limit=76251-1500,2
        self.run_manual("target",74000)
        self.assertEqual(self.stage.moved,[76201-1500,74000])
        self.assertEqual(self.stage.speeds,[0,1])

    def test_short_exit_no_overshoot(self):
        self.stage.pos,self.stage.limit=-12,1
        self.run_manual("start",12)
        self.assertEqual(self.stage.moved,[12])
        self.assertEqual(self.stage.speeds,[0])

    def test_interior_manual_motion(self):
        self.stage.offset=2000
        self.run_manual("target",-250)
        self.run_manual("relative",-249)
        self.assertEqual(self.stage.moved,[-250,-249])
        self.assertEqual(self.stage.speeds,[1,1])

    def test_no_unsafe_manual_motion(self):
        for pos,hard,action,target in [
            (-12,1,"ccw",None),(-12,1,"relative",-13),(-12,1,"start",0),
            (-12,1,"zero",None),(-12,0,"target",1000),(-12,2,"cw",None),
            (76251,2,"cw",None),(76251,2,"relative",76255),(76251,2,"zero",None),
            (0,3,"cw",None),(1000,0,"target",76230),(1000,0,"relative",9),
            (1100,1,"cw",None),(-8000,1,"target",1000)]:
            self.stage.pos,self.stage.limit=pos,hard
            with self.subTest(pos=pos,hard=hard,action=action,target=target),self.assertRaises(RuntimeError):
                self.run_manual(action,target)
        self.assertFalse(self.stage.moved)
        self.assertFalse(self.stage.commands)

    def test_faults_and_soft_limits(self):
        for st in ([1,0,0,1,0,0],[0,1,0,1,0,0],[0,0,0,1,1,0],[0,0,0,2,2,0]):
            with self.assertRaises(RuntimeError):
                manual_plan(-12,0,st,"target",1000)
        for soft,target in ((2,500),(1,1100)):
            with self.assertRaises(RuntimeError):
                manual_plan(1000,0,[0,0,0,0,soft,1],"target",target)
        self.stage.pos,self.stage.limit=-12,1
        with self.assertRaises(RuntimeError):
            self.run_manual("target",1000,release=0)
        with self.assertRaises(RuntimeError):
            self.run_manual("target",1000,expected_start=-11)
        self.assertFalse(self.stage.moved)

    def test_no_second_move_if_release_failed(self):
        self.stage.pos,self.stage.limit=-12,1
        original=self.stage.move
        def stuck(speed,delta):
            original(speed,delta)
            self.stage.limit=1
        self.stage.move=stuck
        with self.assertRaisesRegex(RuntimeError,"限位仍触发"):
            self.run_manual("cw")
        self.assertEqual(self.stage.moved,[38])
        self.assertFalse(any(cmd.startswith("FRP") for cmd in self.stage.commands))

    def test_both_endpoint_commands_release_first(self):
        self.stage.pos,self.stage.limit=-12,1
        with patch("scan_support.time.sleep"):
            self.run_manual("cw")
            self.run_manual("ccw")
        self.assertEqual(self.stage.moved,[38,76189])
        self.assertEqual(self.stage.pos,0)

    def test_recovery_sequence(self):
        moves=[]
        def go(target,table):
            moves.append((target,table))
            return target,100 if len(moves)==24 else 105,None
        self.assertEqual(tune(1000,100,105,2,1,go,10,lambda:None),12)
        self.assertEqual(moves[::2],[(1000-h,1) for h in range(1,9)]+[(950,0),(900,0),(800,0),(500,0)])
        self.assertEqual(planned_range(1000,1000,26,50,True,False,True),(500,2300))
        self.assertEqual(planned_range(1000,1000,-26,2,True,True,False),(448,1000))

    def test_repeat_missed_still_saves(self):
        real_move=self.stage.move
        def move(speed,delta):
            real_move(speed,delta)
            if len(self.peer.events)>=3:
                self.stage.drift=3
        self.stage.move=move
        def accelerated(*args):
            tick=iter(range(1000))
            return tune(*args,clock=lambda:next(tick))
        with patch("xstream_link.tune",accelerated):
            execute(self.stage,self.peer,self.p,self.notify,self.notify,delay=lambda _:None)
        self.assertEqual(len(self.peer.events),6)
        self.assertEqual([e["tuneOk"] for e in self.peer.events],[True]*3+[False]*3)
        self.assertIn(500,self.stage.moved)
        self.assertIn(0,self.stage.speeds)
        self.assertTrue(any("✗" in a[1][-1] for a in self.events if a[0]=="row"))
        self.assertEqual(self.stage.pos,1000)

    def test_standalone_reports(self):
        with patch("xstream_link.Aries",return_value=self.stage),patch("xstream_link.Link",side_effect=AssertionError):
            scan(dict(self.p,linked=False),self.stop,self.notify,folder=self.folder)
        self.check_files(6,0)

    def test_start_baseline_and_repeat_with_tuning(self):
        self.stage.drift=-2
        original=self.stage.move
        def move(speed,delta):
            original(speed,delta)
            if len(self.peer.events)==31:
                self.stage.drift=3 if delta < -1000 else -1
        self.stage.move=move
        self.peer.run="two_pass"
        self.peer.close=lambda:None
        with patch("xstream_link.Aries",return_value=self.stage),patch("xstream_link.Link",return_value=self.peer):
            scan(dict(self.p,count=30,step=.26,do_return=False),self.stop,self.notify,folder=self.folder)
        self.assertEqual(len(self.peer.events),62)
        starts=[(e["seq"],e["rdp"],e["rawRde"]) for e in self.peer.events if e["step"]==0]
        self.assertEqual(starts,[(1,1000,19998),(32,1000,19999)])
        titles=[m[1] for m in self.events if m[0]=="start_reading"]
        self.assertEqual(titles[1],(2,1000,19998,20003,19999,1,True))
        path=next(self.folder.glob("step_scan*.csv"))
        with path.open(encoding="utf-8-sig") as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),62)
        self.assertEqual([rows[31][k] for k in ("步","微调前光栅计数","光栅尺计数","与基准差计数")],
                         ["0","20003","19999","1"])
        m=json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
        self.assertEqual(m["start_records"][1]["diff_counts"],1)
        self.assertEqual(len(m["repeat_diffs_cnt"]),30)

    def test_linked_reports(self):
        self.peer.run="abc12345"
        self.peer.close=lambda:None
        with patch("xstream_link.Aries",return_value=self.stage),patch("xstream_link.Link",return_value=self.peer):
            scan(self.p,self.stop,self.notify,folder=self.folder)
        self.check_files(6,6)

    def check_files(self,rows,n):
        path=next(self.folder.glob("step_scan*.csv"))
        with path.open(encoding="utf-8-sig") as f:
            data=list(csv.reader(f))
        self.assertEqual(data[0],Report.columns)
        self.assertEqual(len(data),rows+1)
        self.assertEqual([r[1] for r in data[1:]],["0","1","2"]*2)
        self.assertEqual(data[1][8:10],["",""])
        self.assertEqual([e[1][1] for e in self.events if e[0]=="row"],[0,1,2]*2)
        m=json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
        self.assertEqual([s["rde"] for s in m["start_records"]],[20000,20000])
        self.assertEqual([s["saved"] for s in m["start_records"]],[bool(n)]*2)
        self.assertEqual(m["saved"],n)
        self.assertEqual(m["repeat_diffs_cnt"],[0,0])
        self.assertEqual(m["scale_step_mean_um"],26)
        self.assertEqual(m["scale_step_sum_um"],52)
        self.assertEqual(m["scale_step_std_um"],0)
        self.assertTrue(m["return_tune"]["ok"])
        self.assertFalse(m["aborted"])

    def test_interlock(self):
        with sole_scanner(self.folder):
            with self.assertRaises(RuntimeError):
                with sole_scanner(self.folder):
                    self.fail("concurrent writer")

    def test_record_path(self):
        settings=self.folder/"kohzu"/"scan_directory.json"
        settings.parent.mkdir()
        self.assertEqual(load_record_path(settings),self.folder/"stepping")
        dest=self.folder/"实验 记录"/"数据"
        folder=prepare_record_path(f'"{dest}"')
        self.assertEqual(folder,dest)
        self.assertEqual(list(dest.iterdir()),[])
        save_record_path(settings,folder)
        self.assertEqual(load_record_path(settings),dest)
        with patch("scan_support.os.replace",side_effect=PermissionError):
            with self.assertRaises(PermissionError):
                save_record_path(settings,self.folder)
        self.assertEqual(load_record_path(settings),dest)
        self.assertFalse(list(settings.parent.glob("*.tmp")))
        for bad in ("","relative",str(settings)):
            with self.assertRaises(ValueError):
                prepare_record_path(bad)

    def test_custom_directory_and_image_separation(self):
        dest=self.folder/"联动 记录"
        self.peer.run="abc12345"
        self.peer.close=lambda:None
        with patch("xstream_link.Aries",return_value=self.stage),patch("xstream_link.Link",return_value=self.peer):
            scan(self.p,self.stop,self.notify,folder=dest)
        self.assertEqual(len(list(dest.glob("*.csv"))),2)
        self.assertEqual(len(list(dest.glob("*.json"))),1)
        self.assertFalse(list(dest.glob("*.tiff")))
        self.assertEqual(len(list(self.folder.glob("*.tiff"))),6)
        self.assertFalse((dest/".scan.lock").exists())
        with sole_scanner(self.folder/"stepping"), self.assertRaisesRegex(RuntimeError,"另一个光栅尺任务"):
            scan(self.p,self.stop,self.notify,folder=self.folder/"其他目录")

    def test_path_error_before_hardware(self):
        with patch("xstream_link.Aries") as device,patch("xstream_link.Link") as camera, \
             patch("scan_support.tempfile.NamedTemporaryFile",side_effect=PermissionError):
            with self.assertRaisesRegex(ValueError,"无法创建或写入"):
                scan(self.p,self.stop,self.notify,folder=self.folder)
        device.assert_not_called()
        camera.assert_not_called()

    def test_path_ui(self):
        from linked_scan_gui import LinkedApp,tk
        root=tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        settings=self.folder/"scan_directory.json"
        dest=self.folder/"手输 中文"
        with patch("threading.Thread.start"),patch.object(LinkedApp,"RECORD_SETTINGS",settings):
            ui=LinkedApp(root)
            ui.folder_var.set(str(dest))
            ui.save_btn.invoke()
            self.assertEqual(load_record_path(settings),dest)
            with patch("tkinter.filedialog.askdirectory",return_value=""):
                ui.browse_btn.invoke()
            self.assertEqual(ui.folder_var.get(),str(dest))
            selected=self.folder/"选择路径"
            with patch("tkinter.filedialog.askdirectory",return_value=str(selected)):
                ui.browse_btn.invoke()
            with patch("os.startfile") as launch:
                ui.open_btn.invoke()
                launch.assert_called_once_with(str(selected))
            root2=tk.Tk()
            root2.withdraw()
            self.addCleanup(root2.destroy)
            reopened=LinkedApp(root2)
            self.assertEqual(reopened.folder_var.get(),str(selected))
            reopened._handle(("poll",0,0,self.stage.read()))
            reopened.folder_var.set("")
            with patch("tkinter.messagebox.showerror") as err:
                reopened.begin(self.p)
                err.assert_called_once()
            self.assertFalse(reopened.scanning)
            reopened.folder_var.set(str(dest))
            reopened.begin(dict(self.p,linked=False))
            self.assertEqual(load_record_path(settings),dest)
            self.assertTrue(all(w.instate(["disabled"]) for w in reopened.folder_widgets))
            with patch("linked_scan_gui.scan") as start:
                reopened.run_scan(reopened.params)
                self.assertEqual(start.call_args.kwargs["folder"],dest)

    def arm_scan(self,arm,**updates):
        p=dict(self.p,repeat=False,arm=arm,do_return=False)
        p.update(updates)
        dest=self.folder/arm
        dest.mkdir()
        self.peer=Peer(self.stage,dest)
        self.peer.run=arm+"12345"
        self.peer.close=lambda:None
        send=self.peer.send
        self.peer.send=lambda k,**msg:None if k=="ABORT" else send(k,**msg)
        with patch("xstream_link.Aries",return_value=self.stage),patch("xstream_link.Link",return_value=self.peer):
            scan(p,self.stop,self.notify,folder=dest)
        return next(dest.glob("step_scan*.csv"))

    def test_separate_arms(self):
        self.stage.drift=-4
        obj=load_object(self.arm_scan("object"))
        self.assertEqual([v for k,v in self.events if k=="object_done"],[obj])
        before=obj.path.read_bytes()
        self.stage.drift=6
        original=self.stage.move
        def move(speed,delta):
            original(speed,delta)
            self.stage.drift=-2 if delta==1 else 6
        self.stage.move=move
        path=self.arm_scan("reference",object_record=obj)
        self.assertEqual(obj.path.read_bytes(),before)
        self.assertEqual([e["seq"] for e in self.peer.events],[1,2,3])
        for i,e in enumerate(self.peer.events):
            self.assertEqual((e["pass"],e["logicalPass"],e["arm"],e["objectRun"]),(1,2,"reference",obj.run))
            self.assertEqual((e["step"],e["baselineCounts"],e["diffCounts"],e["tuneAttempts"]),
                             (i,19996+i*520,2,1))
        m=json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
        self.assertFalse(m["aborted"])
        self.assertEqual(m["start_records"][0]["rde_before_tune"],20006)
        self.assertEqual(m["rde_start_baseline"],19996)
        self.assertEqual(m["repeat_abs_max_cnt"],2)
        with self.assertRaises(RuntimeError):
            load_object(path)
        records=[v for k,v in self.events if k=="record"]
        saved=export_records(self.folder,records)
        with saved.open(encoding="utf-8-sig") as f:
            rows=list(csv.DictReader(f))
        self.assertEqual([r["行程"] for r in rows],["物臂"]*3+["参考臂"]*3)
        self.assertEqual(rows[3]["基准光栅尺计数"],"19996")
        self.assertEqual(rows[3]["与基准差计数"],"2")
        self.assertEqual(rows[3]["批次号"],self.peer.run)

    def test_reference_stops_only_beyond_six_count_tolerance(self):
        obj=load_object(self.arm_scan("object"))
        self.stage.drift=3
        def accelerated(*args):
            tick=iter(range(1000))
            return tune(*args,clock=lambda:next(tick))
        with patch("xstream_link.tune",accelerated):
            with self.assertRaisesRegex(RuntimeError,"第 0 步超差"):
                self.arm_scan("reference",object_record=obj)
        self.assertEqual(len(self.peer.events),0)
        self.assertIn(500,self.stage.moved)

    def test_reference_accepts_six_count_difference(self):
        obj=load_object(self.arm_scan("object"))
        self.stage.drift=6
        path=self.arm_scan("reference",object_record=obj,tol=6)
        self.assertEqual(len(self.peer.events),3)
        self.assertTrue(all(e["tuneOk"] and e["diffCounts"]==6 for e in self.peer.events))
        self.assertFalse(json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))["aborted"])

    def test_reference_uses_all_six_samples(self):
        obj=load_object(self.arm_scan("object"))
        self.stage.pos=1000
        original=self.stage.read
        drift=iter([2,2,3,2,2,2,2,2])
        def read():
            self.stage.drift=next(drift,1)
            return original()
        self.stage.read=read
        self.arm_scan("reference",object_record=obj)
        self.assertEqual(self.peer.events[0]["tuneAttempts"],1)
        self.assertEqual(self.peer.events[0]["diffCounts"],1)

    def test_reference_refuses_invalid_plans(self):
        obj=load_object(self.arm_scan("object"))
        self.stage.moved.clear()
        peer=Peer(self.stage,self.folder)
        for bad in [dict(object_record=None),dict(count=3),dict(step=-.026),dict(start=2),
                    dict(fine=False),dict(repeat=True),dict(tol=7),dict(offset=100)]:
            p=dict(self.p,repeat=False,arm="reference",object_record=obj)
            p.update(bad)
            with self.subTest(bad=bad),self.assertRaises(RuntimeError):
                execute(self.stage,peer,p,self.notify,self.notify,delay=lambda _:None)
        self.assertFalse(hasattr(peer,"total"))
        self.assertFalse(self.stage.moved)
        self.stage.offset=1
        with self.assertRaisesRegex(RuntimeError,"零偏"):
            self.arm_scan("reference",object_record=obj)
        self.assertFalse(self.stage.moved)

    def test_legacy_object_and_corrupt_rows(self):
        path=self.arm_scan("object")
        meta=path.with_suffix(".json")
        m=json.loads(meta.read_text(encoding="utf-8"))
        del m["arm"]
        meta.write_text(json.dumps(m))
        self.assertTrue(load_object(meta).legacy)
        lines=path.read_text(encoding="utf-8-sig").splitlines()
        for bad in [lines[:-1],lines+[lines[-1]],lines[:2]+[lines[2].replace("20520","20521"),lines[-1]]]:
            path.write_text("\n".join(bad),encoding="utf-8-sig")
            with self.assertRaises(RuntimeError):
                load_object(path)
        path.write_text("\n".join(lines),encoding="utf-8-sig")
        meta.write_text(json.dumps(dict(m,aborted=True)))
        with self.assertRaises(RuntimeError):
            load_object(path)

    def test_reopen_partial_table_for_manual_save(self):
        from linked_scan_gui import LinkedApp,tk
        root=tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        with patch("threading.Thread.start"),patch.object(LinkedApp,"RECORD_SETTINGS",self.folder/"pref.json"), \
             patch("tkinter.messagebox.showinfo"):
            ui=LinkedApp(root)
            report=Report(self.folder,"partial",dict(self.p,repeat=False))
            report.meta.update(offset_pulses=0,start_mm=1.)
            report.row(1,0,1000,self.stage.read(),20001,1,0,True,None,True)
            report.finish(RuntimeError("cancelled"))
            ui.view_previous(report.path)
            self.assertEqual(len(ui.records),1)
            self.assertEqual(ui.step_var.get(),"0.026")
            self.assertFalse(ui.start_evt.is_set())
            self.assertIsNone(ui.object_record)
            ui.folder_var.set(str(self.folder))
            ui.export_btn.invoke()
            path=Path(ui.file_var.get())
            self.assertNotEqual(path,report.path)
            self.assertIn("20001",path.read_text(encoding="utf-8-sig"))
            with patch("scan_support.os.fsync",side_effect=OSError),self.assertRaises(OSError):
                export_records(self.folder,ui.records)
            self.assertFalse(list(self.folder.glob("*.tmp")))
            self.assertEqual(len(list(self.folder.glob("扫描记录*.csv"))),1)

    def test_arm_buttons_and_manual_save(self):
        from linked_scan_gui import LinkedApp,tk
        root=tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        path=self.arm_scan("object")
        with patch("threading.Thread.start"),patch.object(LinkedApp,"RECORD_SETTINGS",self.folder/"pref.json"), \
             patch("tkinter.messagebox.askokcancel",return_value=True) as confirm, \
             patch("tkinter.filedialog.askopenfilename",return_value=str(path)), \
             patch("tkinter.messagebox.showinfo") as info,patch("tkinter.messagebox.showerror") as err:
            ui=LinkedApp(root)
            ui._handle(("poll",0,0,self.stage.read()))
            ui.reference_btn.invoke()
            err.assert_called_once()
            self.assertFalse(ui.scanning)
            ui.load_btn.invoke()
            self.assertEqual(len(ui.tree.get_children()),3)
            ui.step_var.set("9")
            ui.tol_var.set("10")
            ui.repeat_var.set(True)
            ui.fine_var.set(False)
            ui.reference_btn.invoke()
            self.assertIn("500",confirm.call_args.args[1])
            self.assertEqual((ui.params["arm"],ui.params["tol"],ui.params["step"]),("reference",6,.026))
            self.assertTrue(ui.params["fine"])
            self.assertFalse(ui.params["repeat"])
            self.events.clear()
            self.arm_scan("reference",object_record=ui.object_record)
            for event in self.events:
                ui._handle(event)
            ui._handle(("scan_end",None))
            self.assertEqual(len(ui.tree.get_children()),6)
            self.assertEqual(len(ui.records),6)
            dest=self.folder/"另存 记录"
            ui.folder_var.set(str(dest))
            ui.export_btn.invoke()
            ui.export_btn.invoke()
            self.assertEqual(len(list(dest.glob("*.csv"))),2)
            self.assertIn(str(dest),info.call_args.args[1])
            with Path(ui.file_var.get()).open(encoding="utf-8-sig") as f:
                self.assertEqual(len(list(csv.DictReader(f))),6)
            ui._handle(("poll",ui.live_epoch,0,self.stage.read()))
            ui.object_btn.invoke()
            self.assertEqual(ui.params["arm"],"object")
            self.assertEqual(len(ui.records),6)
            ui._handle(("record_start",path))
            self.assertFalse(ui.records)
            self.assertFalse(ui.tree.get_children())
            self.assertIsNone(ui.object_record)

    def test_ui(self):
        try:
            from linked_scan_gui import LinkedApp,tk
        except ModuleNotFoundError as exc:
            self.skipTest(str(exc))
        root=tk.Tk()
        root.withdraw()
        self.addCleanup(root.destroy)
        with patch("threading.Thread.start"):
            ui=LinkedApp(root)
        self.assertEqual([v.get() for v in (ui.step_var,ui.count_var,ui.speed_var,ui.return_var)],
                         ["0.100","10","1",False])
        self.assertEqual(ui.tol_var.get(),"6")
        ui._handle(("poll",0,0,self.stage.read()))
        buttons=[ui.btn_zero,ui.btn_home,ui.btn_gostart,ui.btn_cw,ui.btn_ccw,ui.btn_start,ui.btn_stop,
                 ui.btn_estop,ui.linked,ui.spot]
        self.assertTrue(all(b.winfo_manager()=="pack" for b in buttons))
        self.assertGreaterEqual(root.minsize()[0],ui.btn_start.master.winfo_reqwidth())
        ui.step_var.set(".026")
        ui.count_var.set("50")
        with patch.object(ui,"begin") as submit,patch("tkinter.messagebox.askyesno",return_value=True), \
             patch("tkinter.messagebox.askokcancel",return_value=True) as preview:
            for btn,action in zip(buttons,("zero","ccw","start","cw","ccw")):
                btn.invoke()
                self.assertEqual(submit.call_args.args[0]["action"],action)
            ui.btn_start.invoke()
            self.assertFalse(submit.call_args.args[0]["linked"])
            ui.linked.invoke()
            self.assertTrue(submit.call_args.args[0]["linked"])
            self.assertIn("51 张",preview.call_args.args[1])
            self.assertIn("2.300 mm",preview.call_args.args[1])
            ui.spot.invoke()
            self.assertTrue(submit.call_args.args[0]["stationary"])
            self.stage.pos,self.stage.limit=-12,1
            ui._handle(("poll",0,0,self.stage.read()))
            for var,key,expected in ((ui.dist_var,"relative",988),(ui.target_var,"target",1000)):
                var.set("1")
                ui.move_buttons[key].invoke()
                sent=submit.call_args.args[0]
                self.assertEqual((sent["action"],sent["target"],sent["release"]),(key,expected,50))
            self.assertEqual(ui.start_var.get(),"1.000")
            n=submit.call_count
            with patch("tkinter.messagebox.showerror") as err:
                for value in ("","0","-1","0.0001","nan","inf","77"):
                    ui.dist_var.set(value)
                    ui.move_buttons["relative"].invoke()
                self.assertEqual(err.call_count,7)
            self.assertEqual(submit.call_count,n)
            self.stage.pos,self.stage.limit=1000,0
            ui._handle(("poll",0,0,self.stage.read()))
        ui.begin(self.p)
        ui._handle(("start_reading",(2,1000,19998,20003,19999,1,True)))
        self.assertIn("19998",ui.tree.master.cget("text"))
        self.assertIn("20003 → 19999",ui.tree.master.cget("text"))
        self.assertIn("+1 计数",ui.tree.master.cget("text"))
        ui._handle(("row",("第2遍",0,1000,1000,19999,"1.000","0.99995","-0.05","—","1次 +1")))
        self.assertIn("origin",ui.tree.item(ui.tree.get_children()[0],"tags"))
        self.assertTrue(all(c.instate(["disabled"]) for c in ui.inputs))
        self.assertEqual(ui.btn_estop.cget("state"),"normal")
        ui._handle(("scan_end",None))
        ui._handle(("poll",ui.live_epoch,0,self.stage.read()))
        self.assertTrue(all(not c.instate(["disabled"]) for c in ui.inputs))


if __name__=="__main__":
    unittest.main(verbosity=2)
