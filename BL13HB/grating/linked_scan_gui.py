"""Original Kohzu controls plus optional XStream acquisition."""
import csv
import json
import os
import sys
import threading
import tkinter as tk
from contextlib import closing
from pathlib import Path
from tkinter import ttk, messagebox, filedialog

from step_scan_gui import App
from scan_support import (read_offset, planned_range, manual_plan, LIMITS, Report, load_object, export_records,
                          load_record_path, save_record_path, prepare_record_path, record_path)
from xstream_link import Aries, HERE, scan, pulses, manual


class LinkedApp(App):
    ABS_OFFSET_FILE = HERE / "abs_offset.json"
    RECORD_SETTINGS = HERE / "scan_directory.json"

    def _build_ui(self):
        super()._build_ui()
        self.tol_var.set("6")
        self.root.title("光栅尺 × XStream  |  BL13HB · 192.168.1.120 · 轴 1")
        bar = self.btn_start.master
        row = ttk.Frame(self.root,padding=(12,3))
        row.pack(fill="x",after=bar)
        self.object_record = None
        self.records = []
        self.object_btn = ttk.Button(row,text="联动物臂扫描",command=lambda:self.prepare(True,"object"))
        self.reference_btn = ttk.Button(row,text="联动参考臂扫描",command=lambda:self.prepare(True,"reference"))
        self.load_btn = ttk.Button(row,text="载入物臂记录…",command=self.choose_object)
        for button in (self.object_btn,self.reference_btn,self.load_btn):
            button.pack(side="left",padx=(0,8))
        ttk.Separator(row,orient="vertical").pack(side="left",fill="y",padx=(2,10))
        self.linked = ttk.Button(row,text="开始联动扫描",command=lambda:self.prepare(True))
        self.linked.pack(side="left")
        self.spot = ttk.Button(row,text="原位拍一张（不移动）",command=self.stationary)
        self.spot.pack(side="left",padx=12)
        ttk.Label(row,foreground="#175680",
                  text="每臂开始前，在 XStream 点击「光栅联动」").pack(side="left")
        self.status_var.set("上排独立扫描，不拍照。下排联动采集。回零点前请核对 CCW 端净空。")
        self.inputs = [self.btn_start,self.btn_zero,self.btn_home,self.btn_gostart,
                       self.btn_cw,self.btn_ccw,self.linked,self.spot,self.object_btn,self.reference_btn]
        for box in self.root.winfo_children():
            if isinstance(box,ttk.LabelFrame) and box.cget("text")=="参数":
                self.inputs.extend(c for c in box.winfo_children() if not isinstance(c,ttk.Label))
                self._add_manual_controls(box)
        self._add_record_controls()
        self.root.update_idletasks()
        width = max(1160,bar.winfo_reqwidth()+20,row.winfo_reqwidth()+20)
        self.root.minsize(min(width,self.root.winfo_screenwidth()-20),700)
        self.root.geometry(f"{min(width,self.root.winfo_screenwidth()-20)}x{min(850,self.root.winfo_screenheight()-85)}")
        self.abs_lbl.configure(wraplength=max(225,width//4-42),justify="left")
        self.state_sub_lbl.configure(wraplength=max(225,width//4-42),justify="left")
        self.live_epoch = 0
        self.tree.master.configure(text="扫描记录 · 第 0 步为起点")
        self.tree.tag_configure("origin",foreground="#114d73",background="#dfedf9")
        self.tree.tag_configure("miss",foreground="#9d3709",background="#fff2dc")
        self.stopping = False
        self.set_controls(False)

    def _add_record_controls(self):
        bar = ttk.Frame(self.root,padding=(14,4,14,2))
        bar.pack(fill="x",after=self.tree.master)
        ttk.Label(bar,text="扫描记录保存路径").pack(side="left",padx=(0,8))
        try:
            self.record_folder = load_record_path(self.RECORD_SETTINGS)
        except (OSError,ValueError,TypeError,KeyError,RuntimeError):
            self.record_folder = None
            self.status_var.set("扫描记录路径配置无法读取，请重新选择并保存。")
        self.folder_var = tk.StringVar(value=str(self.record_folder or ""))
        self.folder_entry = ttk.Entry(bar,textvariable=self.folder_var,width=48)
        self.folder_entry.pack(side="left",fill="x",expand=True)
        self.folder_entry.bind("<Return>",lambda _:self.apply_folder())
        self.browse_btn = ttk.Button(bar,text="浏览…",width=8,command=self.browse_folder)
        self.save_btn = ttk.Button(bar,text="保存路径",width=10,command=self.apply_folder)
        self.export_btn = ttk.Button(bar,text="手动保存记录",command=self.export_table)
        self.open_btn = ttk.Button(bar,text="打开目录",width=10,command=self.open_folder)
        for button in (self.browse_btn,self.save_btn,self.export_btn,self.open_btn):
            button.pack(side="left",padx=(7,0))
        self.folder_widgets = (self.folder_entry,self.browse_btn,self.save_btn,self.open_btn,self.export_btn,self.load_btn)
        info = ttk.Frame(self.root,padding=(14,2))
        info.pack(fill="x",after=bar)
        self.basis_var = tk.StringVar(value="物臂基准未载入")
        ttk.Label(info,textvariable=self.basis_var,foreground="#175680").pack(side="left",padx=(0,12))
        ttk.Label(info,text="记录文件").pack(side="left",padx=(0,6))
        self.file_var = tk.StringVar()
        self.file_entry = ttk.Entry(info,textvariable=self.file_var,state="readonly")
        self.file_entry.pack(side="left",fill="x",expand=True)

    def show_file(self,path):
        self.file_var.set(str(path))
        self.file_entry.xview_moveto(1)

    def export_table(self):
        if self.scanning or self.stopping:
            return
        if not self.records:
            messagebox.showinfo("手动保存记录","表格中还没有扫描记录。",parent=self.root)
            return
        if not self.apply_folder():
            return
        try:
            path = export_records(self.record_folder,self.records)
        except (ValueError,RuntimeError,OSError,csv.Error) as exc:
            messagebox.showerror("扫描记录未保存",str(exc),parent=self.root)
            return
        self.show_file(path)
        text = f"已手动保存 {len(self.records)} 行"
        self.status_var.set(text+" · "+str(path))
        messagebox.showinfo("手动保存记录",text+"\n"+str(path),parent=self.root)

    def set_basis(self,obj):
        self.object_record = obj
        self.basis_var.set(f"物臂 {obj.run[:8]} · {len(obj.rows)} 点" if obj else "物臂基准未载入")

    def reset_table(self,obj=None):
        self.summary_var.set("")
        self.tree.master.configure(text="扫描记录 · 第 0 步为起点")
        self.tree.delete(*self.tree.get_children())
        self.records.clear()
        if obj:
            self.tree.master.configure(text=f"扫描记录 · 物臂起点 {obj.start/1000:.3f} mm，{obj.rows[0][4]} 计数")
            self.display_rows(obj.run,obj.rows)

    def display_rows(self,run,rows,fine=True):
        for row in rows:
            self.records.append((run,row))
            i = int(row[1])
            values = (*row[:7],f"{float(row[7]):+.2f}","—" if not i else f"{float(row[9]):+.2f}",
                      f"基准 {row[12]}次" if fine else "关")
            self.tree.insert("","end",values=values,tags=() if i else ("origin",))

    def view_previous(self,path):
        """Restore a prior ordinary table after an update, never arm or resume it."""
        try:
            m = json.loads(path.with_suffix(".json").read_text(encoding="utf-8-sig"))
            with path.open(encoding="utf-8-sig",newline="") as f:
                reader = csv.reader(f)
                if next(reader,None)!=Report.columns or m.get("arm") not in (None,"object") or m["repeat"] or m["stationary"]:
                    raise ValueError("仅能恢复完整物臂或普通单遍扫描表格")
                rows = list(reader)
            if not rows or len(rows)!=m["saved"] or m["offset_pulses"]!=self.abs_offset:
                raise ValueError("记录行数或零偏不符")
            if m.get("arm")=="object":
                obj=load_object(path)
                self.set_basis(obj)
                self.reset_table(obj)
            else:
                self.reset_table()
                self.display_rows(m["run"],rows,m["fine_tune"])
            self.show_file(path)
            self.tree.master.configure(text=f"扫描记录 · 历史表格 · 第 0 步起点 {rows[0][5]} mm，{rows[0][4]} 计数")
            self.start_var.set(f"{m['start_mm']:.3f}")
            self.step_var.set(f"{m['step_mm']:.3f}")
            self.count_var.set(str(m["count"]))
            self.speed_var.set(str(m["speed_table"]))
            self.settle_var.set(str(m["settle_s"]))
            self.tol_var.set(str(m["tol_counts"]))
            self.fine_var.set(m["fine_tune"])
            self.return_var.set(m["return"])
            self.status_var.set(f"已恢复上次表格 {len(rows)} 行，可手动保存。未载入物臂基准，未启动扫描。")
        except (OSError,ValueError,TypeError,KeyError,IndexError,csv.Error) as exc:
            self.status_var.set(f"无法恢复旧表格 · {exc}")

    def choose_object(self):
        if self.scanning or self.stopping:
            return
        path = filedialog.askopenfilename(parent=self.root,title="载入物臂自动记录（需同目录 CSV、JSON 及联动日志）",
                    initialdir=str(self.record_folder or HERE.parent),
                    filetypes=[("扫描记录","step_scan_*.csv step_scan_*.json")])
        if not path:
            return
        try:
            obj = load_object(path)
            if obj.offset!=self.abs_offset:
                raise ValueError("当前零偏与物臂不一致，请核对零点。")
            msg = ("旧版单遍记录没有标注物臂，请确认批次用途。\n" if obj.legacy else "")
            msg += (f"{obj.path.name}\n起点 {obj.start/1000:.3f} mm，步幅 {obj.delta:+d} μm，"
                    f"{obj.count+1} 点，起点 {obj.rows[0][4]} 计数。\n"
                    "确认是同一零点的物臂记录？将替换当前表格和行程参数，不移动、不拍摄。")
            if not messagebox.askokcancel("载入物臂基准",msg,parent=self.root):
                return
            self.set_basis(obj)
            self.reset_table(obj)
            self.show_file(obj.path)
            self.start_var.set(f"{obj.start/1000:.3f}")
            self.step_var.set(f"{obj.delta/1000:.3f}")
            self.count_var.set(str(obj.count))
            self.status_var.set("已载入物臂基准 · "+str(obj.path))
        except (OSError,ValueError,TypeError,KeyError,RuntimeError,csv.Error) as exc:
            messagebox.showerror("无法载入物臂记录",str(exc),parent=self.root)

    def browse_folder(self):
        if self.scanning or self.stopping:
            return
        selected = filedialog.askdirectory(parent=self.root,title="选择扫描记录保存目录",
                                            initialdir=str(self.record_folder or HERE.parent))
        if selected:
            self.folder_var.set(selected)
            self.apply_folder()

    def apply_folder(self):
        if self.scanning or self.stopping:
            return False
        try:
            folder = prepare_record_path(self.folder_var.get())
            save_record_path(self.RECORD_SETTINGS,folder)
        except (ValueError,RuntimeError,OSError) as exc:
            messagebox.showerror("扫描记录路径未保存",str(exc),parent=self.root)
            return False
        self.record_folder = folder
        self.folder_var.set(str(folder))
        self.status_var.set("扫描记录路径已保存 · CSV 和 JSON 将写入此目录。图片仍使用 XStream 的 Save Dir。")
        return True

    def open_folder(self):
        try:
            folder = record_path(self.folder_var.get())
            if not folder.is_dir():
                raise ValueError("该目录不存在，请先保存路径。")
            os.startfile(str(folder))
        except (ValueError,RuntimeError,OSError) as exc:
            messagebox.showerror("无法打开扫描记录目录",str(exc),parent=self.root)

    def _add_manual_controls(self,box):
        panel = ttk.Frame(box)
        panel.grid(row=0,column=7,rowspan=2,sticky="nw",padx=(22,0))
        self.dist_var = tk.StringVar()
        self.target_var = tk.StringVar()
        self.move_buttons = {}
        self.move_previews = {}
        for i,(key,label,var,title) in enumerate((
                ("relative","位移量 (mm)",self.dist_var,"相对移动"),
                ("target","目标位置 (mm)",self.target_var,"移动到"))):
            ttk.Label(panel,text=label).grid(row=i,column=0,sticky="e")
            entry = ttk.Entry(panel,textvariable=var,width=10)
            entry.grid(row=i,column=1,padx=(5,8),pady=(0,4))
            button = ttk.Button(panel,text=title,width=10,command=lambda k=key:self.confirm_manual(k))
            button.grid(row=i,column=2,pady=(0,4))
            self.move_buttons[key] = button
            self.inputs.extend((entry,button))
            preview = ttk.Label(panel,foreground="#175680",width=21)
            preview.grid(row=i,column=3,sticky="w",padx=(8,0))
            self.move_previews[key] = preview
            var.trace_add("write",self._refresh_moves)
        self._refresh_moves()

    def _move_target(self,action,current):
        var = {"start":self.start_var,"relative":self.dist_var,"target":self.target_var}[action]
        try:
            value = pulses(float(var.get().strip().replace("−","-")))
        except (ValueError,OverflowError,RuntimeError):
            raise ValueError("请输入毫米数，最小单位 0.001 mm") from None
        if action=="relative":
            if not value:
                raise ValueError("相对位移不能为 0")
            return current+value
        return value

    def _refresh_moves(self,*_):
        for key,var in (("relative",self.dist_var),("target",self.target_var)):
            text = "正向 CW，负向 CCW" if key=="relative" else "按电机坐标定位"
            if self.last_live and var.get().strip():
                try:
                    pos = self.last_live[0]
                    target = self._move_target(key,pos)
                    text = f"到 {target/1000:.3f} mm" if key=="relative" else f"移动 {(target-pos)/1000:+.3f} mm"
                except ValueError:
                    text = "请核对输入"
            self.move_previews[key].configure(text=text)

    def set_controls(self,enabled):
        for widget in self.inputs:
            widget.state(["!disabled" if enabled else "disabled"])
        for widget in self.folder_widgets:
            widget.state(["disabled" if self.scanning or self.stopping else "!disabled"])
        self.btn_stop.state(["!disabled" if self.scanning else "disabled"])

    def live_thread(self):
        while not self.quit_flag.is_set():
            if self.scanning and (self.params or {}).get("action")=="zero":
                self.quit_flag.wait(.1)
                continue
            epoch = self.live_epoch
            try:
                with closing(Aries()) as stage:
                    stage.identity()
                    while epoch==self.live_epoch and not self.quit_flag.is_set():
                        self.q.put(("poll",epoch,read_offset(),stage.read()))
                        self.quit_flag.wait(.25)
            except Exception as exc:
                self.q.put(("offline",epoch,str(exc)[:110]))
                self.quit_flag.wait(1)

    def current(self):
        if not self.last_live or self.scanning or self.stopping:
            raise ValueError("请等待控制器连接并停止当前操作")
        return self.last_live[0]

    def stationary(self):
        if self.last_live and not self.scanning and not self.stopping:
            self.begin(dict(start=None,step=0.0,count=1,speed=0,settle=0.0,linked=True,
                            do_return=False,repeat=False,fine=False,tol=2,stationary=True,
                            expected_start=self.last_live[0],offset=self.abs_offset))

    def on_start(self):
        self.prepare(False)

    def prepare(self,linked,arm=None):
        try:
            current = self.current()
            ref = arm=="reference"
            obj = self.object_record if ref else None
            if ref:
                if not obj:
                    raise ValueError("请先完成联动物臂扫描，或点击「载入物臂记录…」。")
                if obj.offset!=self.abs_offset:
                    raise ValueError("物臂记录与当前零偏不同，请重新核对零点。")
                start,delta,count = obj.start,obj.delta,obj.count
            else:
                start = pulses(float(self.start_var.get())) if self.start_var.get().strip() else current
                delta = pulses(float(self.step_var.get()))
                count = int(self.count_var.get())
            speed = int(self.speed_var.get())
            settle,tol = float(self.settle_var.get()),int(self.tol_var.get().strip() or "2")
            if not delta or not 1<=count<=100000 or not 0<=settle<=60 or not 0<=tol<=40:
                raise ValueError("步幅不能为零，步数 1–100000，到位等待 0–60 秒，容差 0–40 计数")
            repeat,fine,back = self.repeat_var.get(),self.fine_var.get(),self.return_var.get()
            if arm:
                repeat,fine,tol = False,True,min(6,tol)
            end = start+count*delta
            offset = self.abs_offset
            low,high = planned_range(current,start,delta,count,fine,repeat or ref,back)
            if min(start,end,current)+offset<LIMITS[0] or high+offset>LIMITS[1]:
                raise ValueError("扫描绝对位置须在 0.010 至 76.229 mm 内。若停在限位，请先回初始位置。")
            low = max(low,LIMITS[0]-offset)
            purpose = (f"起点拍首张，每遍 {count+1} 张，共 {(count+1)*(1+int(repeat))} 张。"
                       if linked else "独立扫描，仅记录位置，不触发相机。")
            message = (f"当前 {current/1000:.3f} mm，起点 {start/1000:.3f} mm，终点 {end/1000:.3f} mm\n"
                       f"每步 {delta:+d} μm，每遍 {count} 步，共 {1+int(repeat)} 遍。{purpose}\n"
                       + ("结束返回起点。" if back else "结束停在末点。")
                       + (f" 微调最多回退 {500 if repeat or back or ref else 1} μm。" if fine else "")
                       + f"\n含微调的绝对范围 {((low+offset)/1000):.3f} 至 {((high+offset)/1000):.3f} mm。"
                       + "\n请确认沿途净空、绝对坐标正确，且没有其他程序控制此轴。")
            if arm:
                intro = (f"参考臂 · 沿用物臂 {obj.run[:8]} 的行程和基准，含起点逐点微调。"
                         f"\n目标差值 ±{tol} 计数，失败按实测值拍摄，下一步补偿并继续。" if ref else
                         "物臂 · 相机就绪后清空当前表格，保留磁盘文件。")
                message = intro+"\n本次仅扫一遍，启用微调。\n"+message
            if messagebox.askokcancel("核对联动行程" if linked else "核对独立扫描行程",message,parent=self.root):
                if ref:
                    self.start_var.set(f"{start/1000:.3f}")
                    self.step_var.set(f"{delta/1000:.3f}")
                    self.count_var.set(str(count))
                self.begin(dict(start=start/1000,step=delta/1000,count=count,speed=speed,linked=linked,
                                settle=settle,do_return=back,repeat=repeat,fine=fine,tol=tol,
                                expected_start=current,offset=offset,arm=arm,object_record=obj))
        except (ValueError,RuntimeError,OverflowError) as exc:
            messagebox.showerror("检查参数",str(exc),parent=self.root)

    def on_zero(self):
        self.confirm_manual("zero")

    def on_go_home(self):
        self.confirm_manual("ccw",home=True)

    def on_go_edge(self,direction):
        self.confirm_manual(direction)

    def on_go_start(self):
        self.confirm_manual("start")

    def confirm_manual(self,action,home=False):
        try:
            current = self.current()
            offset = self.abs_offset
            p = dict(action=action,speed=1,expected_start=current,offset=offset)
            if action in ("start","relative","target"):
                target = self._move_target(action,current)
                p.update(target=target,speed=int(self.speed_var.get()))
                label = {"start":"回初始位置","relative":"相对移动","target":"移动到目标位置"}[action]
                message = (f"{label} · 速度表 {p['speed']}\n"
                           f"电机 {current/1000:.3f} → {target/1000:.3f} mm，位移 {(target-current)/1000:+.3f} mm\n"
                           f"目标绝对位置 {(target+offset)/1000:.3f} mm")
            elif action=="zero":
                message = ("确认将当前位置设为 0？将先清零光栅尺，再清零电机，并记录绝对偏移。"
                           "\n初始位置将设为 0.000，清空界面记录。已保存文件保留。")
            else:
                label = "回零点（CCW 硬限位，非自设零点）" if home else f"去 {action.upper()} 端"
                end = "76.239" if action=="cw" else "0.000"
                message = (f"{label}？将用速度表 1（2 mm/s）连续驱动至限位。"
                           f"\n绝对端点约 {end} mm。若先触发软限位，将提前停止。")
            st = list(map(int,self.last_live[2][2:]))
            p["release"] = manual_plan(current,offset,st,action,p.get("target"))
            if p["release"]:
                message += f"\n先以速度表 0 退出限位 {p['release']:+d} μm，确认解除后再走剩余行程。"
            message += (f"\n当前绝对位置 {(current+offset)/1000:.3f} mm。"
                        "\n请确认全程净空、无人接触台体且没有其他程序控制此轴。")
            if messagebox.askyesno("确认光栅轴操作",message,parent=self.root,default="no"):
                self.begin(p)
        except (ValueError,RuntimeError,OverflowError) as exc:
            messagebox.showerror("检查参数",str(exc),parent=self.root)

    def begin(self,params):
        if not self.last_live or self.scanning or self.stopping:
            return
        if "action" not in params:
            if (not self.record_folder or self.folder_var.get()!=str(self.record_folder)) and not self.apply_folder():
                return
            params = dict(params,record_folder=self.record_folder)
        self.params = params
        self.scanning = True
        self.live_epoch += 1
        self.abort_flag.clear()
        self.status_var.set("正在检查光栅轴…")
        self.set_controls(False)
        self.start_evt.set()

    def run_scan(self,params):
        def notify(kind,payload):
            self.q.put((kind,payload))
        try:
            if "action" in params:
                manual(params,self.abort_flag,notify)
            else:
                scan(params,self.abort_flag,notify,folder=params["record_folder"])
        except ConnectionRefusedError:
            notify("error","连接被拒绝，请检查光栅尺主控。联动前还需在 XStream 点击「光栅联动」。")
        except Exception as exc:
            notify("error",str(exc))
        finally:
            notify("scan_end",None)

    def _handle(self,msg):
        kind = msg[0]
        if kind in ("poll","offline"):
            if msg[1] != self.live_epoch:
                return
            if self.scanning:
                if kind=="poll" and (self.params or {}).get("action")!="zero":
                    self._handle(("position",msg[3]))
                return
            if kind=="offline":
                self.last_live = None
                self._refresh_moves()
                self.set_controls(False)
                self.state_lbl.config(text="离线")
                self.state_sub_lbl.config(text=msg[2])
                for label in (self.rdp_pls_lbl,self.rde_cnt_lbl,self.dev_lbl):
                    label.config(text="—")
                for label in (self.rdp_mm_lbl,self.rde_mm_lbl,self.abs_lbl,self.dev_sub_lbl):
                    label.config(text="")
                self.conn_var.set("○ 未连接或零偏待核对")
                return
            self.abs_offset = msg[2]
            self.conn_var.set("● 已连接  192.168.1.120  ARIES 1.4.4")
            self.set_controls(not self.stopping)
            kind,msg = "position",("position",msg[3])
        if kind=="position":
            rdp,rde,st = msg[1]
            super()._handle(("live",rdp,rde,["C","STR1",*map(str,st)]))
            self._refresh_moves()
            self.rde_mm_lbl.config(text=f"{rde/20000:.5f} mm")
            return
        if kind=="zero":
            self.abs_offset = msg[1]
            self.start_var.set("0.000")
            self.set_basis(None)
            self.reset_table()
            self.show_file("")
            return
        if kind=="record_start":
            if self.params.get("arm")=="object":
                self.set_basis(None)
            self.reset_table(self.params.get("object_record"))
            self.show_file(msg[1])
            return
        if kind=="record":
            self.records.append(msg[1])
            return
        if kind=="object_done":
            self.set_basis(msg[1])
            return
        if kind=="scan_end":
            self.live_epoch += 1
            self.last_live = None
            self.scanning = False
            self.params = None
            self.set_controls(False)
            return
        if kind=="stopped":
            self.stopping = False
            self.status_var.set(msg[1])
            return
        if kind=="error":
            self.status_var.set("操作停止 · "+msg[1])
            messagebox.showwarning("光栅轴操作停止",msg[1],parent=self.root)
            return
        if kind=="start_reading":
            trip,pos,baseline,pre,rde,diff,ok = msg[1]
            title = f"扫描记录 · 第 0 步起点 {pos/1000:.3f} mm  |  第 1 遍基准 {baseline} 计数"
            if trip==2:
                title += f"  |  第 2 遍 {pre} → {rde} 计数，差 {diff:+d} 计数（{diff/20:+.2f} μm）"
                if not ok:
                    title += " ✗"
            self.tree.master.configure(text=title)
            return
        if kind=="row":
            tags = ("miss",) if "✗" in msg[1][-1] else ("origin",) if msg[1][1]==0 else ()
            item = self.tree.insert("","end",values=msg[1],tags=tags)
            self.tree.see(item)
            if self.params:
                trip,i = msg[1][:2]
                total = 1 if self.params.get("stationary") else self.params["count"]+1
                self.status_var.set(f"{trip} · 已保存 {i+1}/{total} 张" if self.params.get("linked")
                                    else f"{trip} · 已完成 {i}/{total-1} 步")
            return
        super()._handle(msg)

    def on_estop(self):
        self.abort_flag.set()
        if self.stopping:
            return
        self.stopping = True
        self.set_controls(False)
        def stop():
            try:
                with closing(Aries()) as stage:
                    stage.query("STP1/1")
                    self.q.put(("stopped","已发送 STP1/1，请核对轴状态"))
            except Exception as exc:
                self.q.put(("stopped","停止请求失败"))
                self.q.put(("error",f"停止失败，请使用现场硬件急停。{exc}"))
        threading.Thread(target=stop,daemon=True).start()

    def on_close(self):
        if self.scanning or self.stopping:
            self.on_stop()
            return
        super().on_close()


if __name__=="__main__":
    root = tk.Tk()
    app = LinkedApp(root)
    if len(sys.argv)==3 and sys.argv[1]=="--view-record":
        app.view_previous(Path(sys.argv[2]))
    root.mainloop()
