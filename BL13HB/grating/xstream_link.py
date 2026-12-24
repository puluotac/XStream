"""Local BL13HB step-and-shoot. All physical positions are integer motor pulses (µm)."""
import csv
import json
import math
import os
import select
import socket
import time
import uuid
from contextlib import closing, contextmanager, nullcontext
from pathlib import Path
from scan_support import (LIMITS, Report, ARMS, ObjectRecord, load_object, read_offset, require, tune, set_zero, move_edge,
                          manual_plan, check_limit_config, prepare_record_path)

HERE = Path(__file__).resolve().parent
PORT = 42321
PROTOCOL = 2  # Step 0 is photographed before the first scan increment.
HOST = "192.168.1.120"
NIC = "192.168.1.100"


class Aries:
    """Only controller 2, axis 1. Never silently retry a movement after a timeout."""
    def __init__(self):
        self.sock = socket.create_connection((HOST, 12321), 3, source_address=(NIC, 0))
        self.stream = self.sock.makefile("rb")

    def close(self):
        self.stream.close()
        self.sock.close()

    def query(self, command, timeout=3):
        self.sock.settimeout(timeout)
        self.sock.sendall(command.encode("ascii") + b"\r\n")
        raw = self.stream.readline(512)
        parts = raw.decode("ascii").split()
        require(raw.endswith(b"\r\n") and parts[:2] == ["C", command.split("/")[0]],
                f"{command} 应答异常 {raw!r}")
        return parts[2:]

    def identity(self):
        require(self.query("IDN") == ["ARIES", "1", "4", "4"] and
                self.query("RIP") == HOST.split("."), "光栅尺主控身份不符")

    def profile(self, speed):
        self.identity()
        snapshot = json.loads((HERE / "settings_snapshot.json").read_text(encoding="utf-8-sig"))
        self.offset = read_offset()
        for key, value in {7: 0, 11: 0, 31: 4, 32: 0, 33: 20, 34: 1,
                           41: 1, 42: 1, 43: 100, 44: 100}.items():
            require(self.query(f"RSY1/{key}") == [str(key), str(value)], f"SYS{key} 与标定不符")
        soft = self.query("RSY1/13")
        require(soft in (["13", "0"], ["13", "1"]), "软限位回读失败")
        low, high = (n-self.offset for n in LIMITS)
        self.soft = None
        if soft[1] == "1":
            upper, lower = self.query("RSY1/14"), self.query("RSY1/15")
            require(len(upper) == len(lower) == 2 and upper[0] == "14" and lower[0] == "15", "软限位异常")
            low, high = max(low, int(lower[1])+1), min(high, int(upper[1])-1)
            self.soft = int(lower[1]), int(upper[1])
        for index in {0,speed}:
            table = self.query(f"RTB1/{index}")
            require(table == snapshot["rtb"][f"1/{index}"], "速度表与光栅尺快照不符")
        return low, high

    def read(self):
        rdp, = self.query("RDP1")
        rde, = self.query("RDE1")
        st = list(map(int, self.query("STR1")))
        require(len(st) == 6 and 0 <= st[2] <= 3 and st[5] in (0, 1), f"STR1 异常 {st}")
        return int(rdp), int(rde), st

    def move(self, speed, delta):
        require(type(speed) is int and speed in range(12) and type(delta) is int and delta,
                "无效的位移或速度表")
        reply = self.query(f"RPS1/{speed}/{delta}/0", max(60, abs(delta)/500 + 30))
        require(not reply, f"移动应答格式异常 {reply}")


@contextmanager
def sole_scanner(folder):
    import msvcrt
    with (folder / ".scan.lock").open("a+b") as lock:
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError as exc:
            raise RuntimeError("另一个光栅尺任务正在进行") from exc
        yield


class Link:
    def __init__(self, stop, port=PORT):
        self.stop = stop
        self.run = uuid.uuid4().hex
        self.sock = socket.create_connection(("127.0.0.1", port), 3)
        self.sock.settimeout(3)
        self.buf = b""

    def close(self):
        self.sock.close()

    def send(self, kind, **data):
        msg = dict(v=PROTOCOL, type=kind, run=self.run, **data)
        self.sock.sendall(json.dumps(msg, allow_nan=False).encode("utf-8") + b"\n")

    def receive(self, expected, timeout):
        until = time.monotonic() + timeout
        while b"\n" not in self.buf:
            require(not self.stop.is_set(), "用户已停止")
            left = until - time.monotonic()
            require(left > 0, f"等待 {expected} 超时，未重发")
            if not select.select([self.sock], [], [], min(0.1, left))[0]:
                continue
            block = self.sock.recv(8192)
            require(block, f"等待 {expected} 时 XStream 断开")
            self.buf += block
            require(len(self.buf) <= 16384, "应答过长")
        raw, self.buf = self.buf.split(b"\n", 1)
        msg = json.loads(raw)
        require(msg.get("v") == PROTOCOL, "联动版本不一致，请重启新版 XStream 和光栅尺程序")
        require(msg.get("run") == self.run, "XStream 批次不符")
        require(msg.get("type") == expected, msg.get("detail", f"未收到 {expected}"))
        return msg

    def guard(self):
        require(not self.stop.is_set(), "用户已停止")
        require(not self.buf and not select.select([self.sock], [], [], 0)[0],
                "XStream 断开、取消或发来意外应答，停止后续移动")


def pulses(mm):
    n = mm * 1000
    require(math.isfinite(n) and abs(n-round(n)) < 1e-7, "位置和步幅必须是 0.001 mm 的整数倍")
    return round(n)


def check_state(reading, expected, feedback=False):
    pos, _, st = reading
    require(pos == expected, f"目标 {expected}，控制器实读 {pos}，停止")
    require(len(st) == 6 and not any(st[i] for i in (0, 1, 3, 4)), f"未停稳、急停或限位 STR1={st}")
    require(not feedback or st[5] == 1, f"定位反馈未成功 STR1={st}")


def stable(stage, target, feedback, guard, pause):
    for _ in range(5):
        values = []
        for i in range(6):
            if i:
                pause(0.1)
            guard()
            reading = stage.read()
            check_state(reading, target, feedback)
            values.append(reading[1])
        if max(values) - min(values) <= 1:
            return reading, min(values), max(values)
    raise RuntimeError("光栅尺未稳定，连续 6 次读数的极差须 ≤1 计数")


def manual(p, stop, notify):
    folder = HERE.parent / "stepping"
    folder.mkdir(parents=True, exist_ok=True)
    with sole_scanner(folder), closing(Aries()) as stage:
        low, high = stage.profile(p["speed"])
        before = stage.read()
        pos, _, st = before
        require(not stop.is_set() and (pos,stage.offset) == (p["expected_start"],p["offset"]),
                "操作已取消或起点有变化，请重新确认")
        action = p["action"]
        bounds = low+stage.offset, high+stage.offset
        leg = manual_plan(pos,stage.offset,st,action,p.get("target"),bounds)
        require(p.get("release",leg)==leg,"限位状态已变化，请重新确认")
        if leg:
            check_limit_config(stage)
            fresh = stage.read()
            require(fresh[0]==pos and fresh[2]==st and not stop.is_set(),
                    "退出前位置或限位状态变化，已取消")
            notify("status",f"正在以速度表 0 退出限位 {leg:+d} μm…")
            stage.move(0,leg)
            pos += leg
            before = stage.read()
            notify("position",before)
            require(not any(before[2][3:5]),"退出后限位仍触发，已停止，请核对位置和限位传感器")
            check_state(before,pos,True)
            require((before[1]-fresh[1])*leg>0, "光栅尺未确认退出方向，已停止")
            before = stable(stage,pos,True,lambda:require(not stop.is_set(),"已停止"),stop.wait)[0]
            require(not stop.is_set(),"已停止")
        if action == "zero":
            offset, final = set_zero(stage, before)
            notify("zero",offset)
            message = "已清零，绝对位置保持不变"
        elif action in ("cw","ccw"):
            final = move_edge(stage, action=="cw", before, stop, lambda r: notify("position",r))
            message = f"已到 {action.upper()} 端" + ("（软限位）" if final[2][4] else "（硬限位）")
        else:
            target = p["target"]
            delta = target-pos
            if delta:
                require(not stop.is_set(), "已取消")
                stage.move(p["speed"],delta)
            final = before if leg and not delta else stable(
                stage,target,bool(delta),lambda:require(not stop.is_set(),"已停止"),stop.wait)[0]
            message = "已回初始位置" if action=="start" else f"移动完成 · 位移 {(target-p['expected_start'])/1000:+.3f} mm"
        notify("position",final)
        notify("status",f"{message} · 电机 {final[0]/1000:.3f} mm，光栅尺 {final[1]/20000:.5f} mm")


def execute(stage, link, p, log, notify, bounds=LIMITS, delay=time.sleep, report=None, stop=None):
    """One motion path for standalone and linked operation. Bounds are absolute µm."""
    linked = link is not None
    stationary = bool(p.get("stationary"))
    passes = 2 if p.get("repeat") and not stationary else 1
    count, speed, settle = p["count"], p["speed"], p["settle"]
    fine, tol = p["fine"] and not stationary, p["tol"]
    arm = p.get("arm")
    reference = arm=="reference"
    obj = p.get("object_record")
    if arm:
        require(arm in ARMS and linked and passes==1 and not stationary and fine and 0<=tol<=6,
                "物臂和参考臂须分别联动单遍扫描，开启微调，容差不超过 6 计数")
        require(not reference or isinstance(obj,ObjectRecord),"请先完成或载入物臂扫描记录")
    require(isinstance(count,int) and 1 <= count <= 100000 and speed in range(12)
            and 0 <= settle <= 60 and 0 <= tol <= 40, "检查步数、速度表、等待时间及容差")
    low, high = stage.profile(speed)
    origin = getattr(stage,"offset",0)
    require(p.get("offset",origin)==origin, "零偏变化，请重新核对")
    low, high = max(low,bounds[0]-origin), min(high,bounds[1]-origin)
    pos, enc, st = stage.read()
    require(p.get("expected_start",pos)==pos, "扫描前位置已变化，请重新核对起点")
    check_state((pos,enc,st),pos)
    start = pos if p["start"] is None else pulses(p["start"])
    delta = pulses(p["step"])
    require((stationary and linked and start==pos and delta==0 and count==1) or
            (not stationary and delta!=0), "原位模式仅拍一张，扫描步幅不能为零")
    frames = 1 if stationary else count+1
    bases = obj.bases(start,delta,count,origin) if reference else {}

    def in_range(n):
        require(low <= n <= high, f"位置 {n} μm 不在允许范围 {low} 至 {high} μm")

    def guard():
        if stop is not None:
            require(not stop.is_set(),"已停止")
        if linked:
            link.guard()

    for n in (pos,start,start+count*delta):
        in_range(n)
    # XStream checks positions in the fixed CCW frame. Retain raw readings too.
    plan = dict(count=count, passes=passes, start=start+origin, delta=delta, stationary=stationary,
                speed=speed, settle=settle, fine=fine, tolerance=tol, initialRdp=pos+origin,
                initialRde=enc+origin*20, originUm=origin, returnToStart=p["do_return"])
    output = None
    if arm:
        # Each arm is independently armed. The XStream pass counter restarts at 1.
        plan.update(arm=arm,logicalPass=2 if reference else 1,
                    objectRun=obj.run if reference else link.run)
    if report:
        report.meta.update(start_mm=start/1000,start_pulses=start,step_pulses=delta,
                           rdp_before=pos,rde_before=enc,offset_pulses=origin)
        if reference:
            report.meta.update(object_run=obj.run,object_csv=str(obj.path),
                               rde_start_baseline=bases[start],object_counts=list(bases.values()))
    if linked:
        notify("status","等待 XStream 确认相机及保存目录…")
        link.send("BEGIN",**plan)
        ack = link.receive("ARMED",50)
        require(ack["total"]==frames*passes,"拍摄数量不符")
        timeout = 40+float(ack["exposureMs"])/1000
        output = Path(ack["dir"])
        if report:
            report.meta["directory"] = str(output)
    if report:
        notify("record_start",report.path)
    seq = 0
    files = set()

    def go(target, table):
        nonlocal pos
        in_range(target)
        guard()
        reading = stage.read()
        check_state(reading,pos)
        if target != pos:
            require(not stationary,"原位模式拒绝移动")
            guard()
            stage.move(table,target-pos)
            pos = target
            delay(settle)
            reading = stage.read()
            check_state(reading,target,True)
        guard()
        return reading

    def position(target, reference_base=None):
        moved = pos != target
        pre = go(target,speed)[1]
        base = reference_base if reference else bases.get(target)
        settled = None
        def assess(value,feedback):
            # Feed the worst actual sample to the original tuning loop so a
            # transient in-range reading cannot terminate correction early.
            nonlocal settled
            settled = None
            if abs(value-base)>tol:
                return value
            settled = stable(stage,target,feedback,guard,delay)
            return max(settled[1:],key=lambda n:abs(n-base))

        def adjust(n,table):
            result = go(n,table)
            if n!=target:
                return result
            return n,assess(result[1],True),result[2]

        if reference:
            tries = tune(target,base,assess(pre,moved),tol,speed,adjust,low,guard)
        else:
            tries = tune(target,base,pre,tol,speed,go,low,guard) if fine else 0
        feedback = moved or tries>0
        reading,minimum,maximum = settled or stable(stage,target,feedback,guard,delay)
        notify("position",reading)
        diff = reading[1]-base if reference else reading[1]-bases.setdefault(target,reading[1])
        ok = not fine or abs(diff)<=tol
        if reference:
            ok = base-tol<=minimum<=maximum<=base+tol
        return reading,minimum,maximum,pre,tries,diff,ok,feedback

    for wire_pass in range(1,passes+1):
        trip = 2 if reference else wire_pass
        label = ARMS.get(arm,f"第{trip}遍")
        prior = None
        for i in range(frames):
            object_motor = start+delta*i
            target = object_motor
            baseline = bases[object_motor] if reference else None
            progress = label+" · " + (f"第 {i+1}/{frames} 张" if linked else f"第 {i}/{count} 步")
            notify("status",f"{progress}  正在定位")
            reading,minimum,maximum,pre,tries,diff,ok,moved = position(target,baseline)
            rdp,rde,st = reading
            if reference and report:
                report.meta.setdefault("reference_steps",[]).append(dict(step=i,
                    object_motor_pulses=object_motor,reference_motor_pulses=rdp,
                    target_motor_pulses=target,object_grating_counts=baseline,
                    reference_grating_counts=rde,diff_counts=diff,
                    tune_attempts=tries,within_tolerance=ok))
            change = None if prior is None else rde-prior
            prior = rde
            offset = (rde-rdp*20)/20
            if i==0:
                notify("start_reading",(trip,rdp,bases[start],pre,rde,diff,ok))
            if reference and not ok:
                if report:
                    report.meta["failed_point"] = dict(step=i,target=target,base=baseline,pre=pre,
                        attempts=tries,rde=rde,diff=diff,minimum=minimum,maximum=maximum)
                raise RuntimeError(f"参考臂第 {i} 步超差，未触发拍摄。物臂 {baseline}，"
                                   f"微调 {tries} 次后 {minimum} 至 {maximum}，容差 ±{tol} 计数。")
            if linked:
                seq += 1
                event = {"seq":seq,"pass":wire_pass,"step":i,"target":target+origin,"rdp":rdp+origin,
                         "offsetUm":offset,"rde":rde+origin*20,"str":st,"samples":6,
                         "min":minimum+origin*20,"max":maximum+origin*20,
                         "rawRdp":rdp,"rawRde":rde,"originUm":origin,"tuneAttempts":tries,
                         "diffCounts":diff,"tuneOk":ok}
                if arm:
                    event.update(arm=arm,logicalPass=trip,objectRun=plan["objectRun"],
                                 baselineCounts=baseline if reference else rde)
                notify("status",f"{progress}  等待新曝光和 TIFF 写入")
                log("READY",event,"")
                guard()
                link.send("READY",**event)
                reply = link.receive("DONE",timeout)
                require(all(reply.get(k)==v for k,v in event.items()),"DONE 步号或位置不符")
                file = Path(reply["file"])
                require(file.parent==output and file not in files and file.suffix.lower()==".tiff"
                        and file.is_file() and file.stat().st_size>158,"TIFF 缺失、重复或不完整")
                files.add(file)
                log("DONE",event,str(file))
            if report:
                row = report.row(trip,i,target,reading,pre,tries,diff,ok,change,linked)
                notify("record",(report.meta["run"],row))
            note = "关" if not fine else (f"基准 {tries}次" if trip==1 else f"{tries}次 {diff:+d}")
            if not ok:
                note += " ⚠实测继续" if reference else " ✗"
            notify("row",(label,i,target,rdp,rde,f"{rdp/1000:.3f}",
                          f"{rde/20000:.5f}",f"{offset:+.2f}","—" if change is None else f"{change/20:+.2f}",note))
            if linked:
                after = stage.read()
                check_state(after,target,moved)
                require(abs(after[1]-rde)<=1,"拍摄前后位置变化超过 1 计数，请核对末张图像")
    if p["do_return"] and not stationary:
        notify("status","正在返回起点并核对基准…")
        last,_,_,_,tries,diff,ok,_ = position(start)
        if report:
            report.meta.update(rdp_end=last[0],rde_end=last[1],
                               return_tune=dict(attempts=tries,diff_cnt=diff,ok=ok))
            if not ok:
                report.meta["out_of_tolerance"] += 1
        log("RETURN",dict(rdp=last[0]+origin,rde=last[1]+origin*20,str=last[2],
                          rawRdp=last[0],rawRde=last[1],originUm=origin,diffCounts=diff,tuneOk=ok),"")
    guard()
    if linked:
        link.send("END")
        require(link.receive("COMPLETE",10)["saved"]==seq,"最终张数不符")
    return output


def scan(params, stop, notify, bounds=LIMITS, folder=None):
    # The hardware lock must not follow the user-selected output directory.
    lock_dir = HERE.parent / "stepping"
    lock_dir.mkdir(parents=True,exist_ok=True)
    folder = prepare_record_path(lock_dir if folder is None else folder)
    linked = params.get("linked",True)
    with sole_scanner(lock_dir), closing(Aries()) as stage, (
        closing(Link(stop)) if linked else nullcontext()
    ) as link:
        run = link.run if linked else uuid.uuid4().hex
        path = folder / f"grating_{run}.csv"
        with path.open("x",encoding="utf-8-sig",newline="") if linked else nullcontext() as stream:
            if linked:
                writer = csv.writer(stream)
                fields = ["seq","pass","step","target","rdp","rde","min","max","str","offsetUm",
                          "rawRdp","rawRde","originUm","tuneAttempts","diffCounts","tuneOk"]
                if params.get("arm"):
                    fields.extend(("arm","logicalPass","objectRun","baselineCounts"))
                writer.writerow(["time","state",*fields,"file_or_error"])
            def log(kind,data,detail):
                if linked:
                    writer.writerow([time.strftime("%Y-%m-%d %H:%M:%S"),kind,
                                     *(data.get(k,"") for k in fields),detail])
                    stream.flush()
                    os.fsync(stream.fileno())
            report = Report(folder,run,params)
            try:
                output = execute(stage,link,params,log,notify,bounds,stop.wait,report,stop)
                log("COMPLETE",{},str(output))
            except Exception as exc:
                if linked:
                    try:
                        link.send("ABORT",reason=str(exc)[:300])
                    except OSError:
                        pass
                notify("summary",report.finish(exc)+" · 记录文件 "+report.path.name)
                log("ERROR",{},str(exc))
                raise
            notify("summary",report.finish())
            if params.get("arm")=="object":
                notify("object_done",load_object(report.path))
            notify("status",("联动完成 · " if linked else "扫描完成 · ")+str(report.path))
            return output
