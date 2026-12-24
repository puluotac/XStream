"""Shared ARIES routines for both standalone and camera-linked scanning."""
import csv
import json
import os
import statistics
import tempfile
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
OFFSET = HERE / "abs_offset.json"
TRAVEL = 76239
LIMITS = (10, TRAVEL-10)
RELEASE_UM = 50  # Maximum table-0 first leg when leaving a hard limit.
RECOVERY = (50, 100, 200, 500)


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def record_path(value):
    text = str(value).strip()
    if text.startswith('"') and text.endswith('"'):
        text = text[1:-1]
    folder = Path(text).expanduser()
    if not folder.is_absolute() or any(part==".." for part in folder.parts):
        raise ValueError("请输入完整的扫描记录文件夹路径，或点击「浏览」选择文件夹。")
    return folder


def prepare_record_path(value):
    folder = record_path(value)
    try:
        folder.mkdir(parents=True,exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=folder,prefix=".step_scan_write_",suffix=".tmp") as probe:
            probe.write(b"ok")
            probe.flush()
            os.fsync(probe.fileno())
    except OSError as exc:
        raise ValueError(f"扫描记录目录无法创建或写入，请检查路径和权限。\n{folder}\n{exc}") from exc
    return folder


def load_record_path(settings):
    try:
        text = settings.read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        return settings.parent.parent / "stepping"
    return record_path(json.loads(text)["directory"])


def save_record_path(settings,folder):
    # Keep the last good preference if the write is interrupted.
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(dir=settings.parent,delete=False,mode="w",
                                         encoding="utf-8",suffix=".tmp") as stream:
            tmp = Path(stream.name)
            json.dump({"directory":str(folder)},stream,ensure_ascii=False,indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp,settings)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)


def read_offset(path=OFFSET):
    require(not path.with_suffix(".pending").exists(), "上次清零未核实，禁止移动，请核对零点和偏移文件")
    n = json.loads(path.read_text(encoding="utf-8-sig"))["offset_pulses"]
    require(type(n) is int and -2 <= n <= TRAVEL+2, "绝对偏移无效")
    return n


def set_zero(stage, before, path=OFFSET):
    """Write encoder first. An interrupted sequence leaves a persistent interlock."""
    rdp, rde, st = before
    require(not any(st[i] for i in (0, 1, 3, 4)), "驱动中、急停或限位时不能清零")
    old = read_offset(path)
    require(old == stage.offset, "零偏已变化")
    new = old+rdp
    require(0 <= new <= TRAVEL, "绝对位置超出标定范围")
    limits = stage.soft
    if limits:
        lo, hi = limits
        require(-134217728 <= lo-rdp < 0 < hi-rdp <= 134217727,
                "清零后软限位无法保留原物理范围")
    pending = path.with_suffix(".pending")
    with pending.open("x", encoding="utf-8") as f:
        json.dump(dict(old=old, rdp=rdp, rde=rde, soft=limits, new=new), f)
        f.flush()
        os.fsync(f.fileno())
    try:
        stage.query("WRE1/0")
        time.sleep(.05)
        stage.query("WRP1/0")
        time.sleep(.1)
        if limits and rdp:
            # Keep both protections enabled and write the tighter side first.
            changes = [(14,hi-rdp),(15,lo-rdp)]
            for key, val in changes if rdp > 0 else reversed(changes):
                stage.query(f"WSY1/{key}/{val}")
                require(stage.query(f"RSY1/{key}") == [str(key),str(val)], "软限位回读异常")
        final = stage.read()
        require(final[0]==0 and abs(final[1])<=1 and not any(final[2][i] for i in (0,1,3,4)), "清零回读异常")
        temp = path.with_suffix(".tmp")
        with temp.open("w", encoding="utf-8") as f:
            json.dump(dict(offset_pulses=new, note="绝对位置 = RDP1 + offset_pulses，CCW 边为 0"),
                      f, ensure_ascii=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp, path)
        pending.unlink()
        return new, final
    except Exception as exc:
        raise RuntimeError(f"清零未完整确认，请暂停操作并核对控制器和 {pending}。{exc}") from exc


def manual_plan(pos, offset, st, action, target=None, bounds=LIMITS):
    """Check the same constraints in the preview and again on fresh controller data.

    Return a signed, bounded first leg only for a confirmed hard-limit departure.
    Targets use the displayed motor coordinate, bounds use the CCW coordinate.
    """
    require(len(st)==6, "控制器状态不完整")
    require(st[1]==0, "急停已触发，禁止移动")
    require(st[0]==0, "光栅轴正在运动，请等待停止")
    hard, soft = st[3:5]
    require(hard in (0,1,2) and soft in (0,1,2) and not (hard and hard==soft),
            f"限位信号冲突，请核对传感器。硬限位 {hard}，软限位 {soft}")
    absolute = pos+offset
    if action=="zero":
        require(not hard and not soft, "限位触发时禁止清零，请先向行程内退出")
        require(0<=absolute<=TRAVEL, "当前位置超出标定范围，禁止清零")
        return 0
    if action in ("cw","ccw"):
        direction = 1 if action=="cw" else -1
    else:
        require(action in ("start","relative","target") and type(target) is int, "无效的手动目标")
        direction = (target>pos)-(target<pos)
    if hard==1 or soft==2:
        require(direction>0, "CCW 限位已触发，只允许向 CW（正方向）退出")
    if hard==2 or soft==1:
        require(direction<0, "CW 限位已触发，只允许向 CCW（负方向）退出")
    low, high = bounds
    if action not in ("cw","ccw"):
        require(low <= target+offset <= high,
                f"目标绝对位置 {(target+offset)/1000:.3f} mm 超出允许范围 {low/1000:.3f} 至 {high/1000:.3f} mm")
    if not hard:
        require(-5 <= absolute <= TRAVEL+5,
                f"绝对位置 {absolute/1000:.3f} mm 异常，未检测到对应硬限位，请核对零点")
        return 0
    edge = 0 if hard==1 else TRAVEL
    require(abs(absolute-edge)<=RELEASE_UM, "硬限位与绝对位置不符，请核对零点及限位接线")
    distance = RELEASE_UM if action in ("cw","ccw") else min(RELEASE_UM,abs(target-pos))
    step = direction*distance
    require(low <= absolute+step <= high, "短程退出无法到达允许范围，请核对零点及软限位")
    return step


def check_limit_config(stage):
    for key, expected in ((8,0),(21,0),(99,1)):
        require(stage.query(f"RSY1/{key}") == [str(key),str(expected)], "限位配置与快照不同")


def move_edge(stage, cw, before, stop, show):
    """Only a deliberate endpoint operation may drive to a limit."""
    wanted = 2 if cw else 1
    sign = 1 if cw else -1
    def arrived(st):
        return st[3] == wanted or st[4] == (1 if cw else 2)
    require(not before[2][0] and not before[2][1], "驱动中或急停")
    if arrived(before[2]):
        return before
    require(before[2][3] in (0,3-wanted) and before[2][4] in (0,wanted),
            "限位状态异常")
    check_limit_config(stage)
    require(not stop.is_set(), "已取消")
    began = time.monotonic()
    try:
        stage.query(f"FRP1/1/{0 if cw else 1}")
        while not stop.wait(.15):
            reading = stage.read()
            pos, _, st = reading
            show(reading)
            elapsed = time.monotonic()-began
            require(not st[1] and elapsed < 120, "急停或端点移动超时")
            if arrived(st):
                break
            require(-5 <= pos+stage.offset <= TRAVEL+5 and sign*(pos-before[0]) >= -2,
                    "位置或运动方向异常")
            require(elapsed <= 1 or st[0], "未到限位就停止")
    finally:
        try:
            stage.query("STP1/0")
        except Exception:
            # A timeout can leave the first stream unusable.
            from contextlib import closing
            with closing(type(stage)()) as other:
                other.query("STP1/1")
            raise
    time.sleep(.2)
    final = stage.read()
    require(not stop.is_set() and arrived(final[2]) and not any(final[2][:2]),
            "未确认到达端点，请检查状态")
    return final


def planned_range(current, start, delta, count, fine, repeat, back):
    end = start+count*delta
    lowest = min(start,end)
    if fine:
        lowest -= 1
        if repeat:
            lowest = min(start,end)-max(RECOVERY)
        elif back:
            lowest = min(lowest,start-max(RECOVERY))
    return min(current,lowest), max(current,start,end)


def tune(target, base, initial, tol, speed, move, low, guard, clock=time.monotonic):
    """Return number of completed pairs. Never leave the target for an invalid backoff."""
    if base is not None and abs(initial-base) <= tol:
        return 0
    attempts = 0
    def pair(h, table):
        nonlocal attempts
        guard()
        move(target-h, table)
        value = move(target, table)[1]
        attempts += 1
        return base is None or abs(value-base) <= tol
    for h in range(1,9):
        if target-h < low:
            break
        if pair(h,speed):
            return attempts
    if base is not None and target-low >= 1:
        end = clock()+30
        while clock() < end:
            for h in (*RECOVERY,1,2,3,4):
                if clock() >= end:
                    return attempts
                if target-h >= low and pair(h,0 if h in RECOVERY else speed):
                    return attempts
    return attempts


ARMS = {"object":"物臂","reference":"参考臂"}


@dataclass(frozen=True)
class ObjectRecord:
    path: Path
    run: str
    start: int
    delta: int
    count: int
    offset: int
    rows: tuple
    legacy: bool

    def bases(self,start,delta,count,offset):
        require(self.offset==offset, "零偏与物臂记录不同，请核对零点并重做物臂扫描")
        require((start,delta,count)==(self.start,self.delta,self.count)
                and len(self.rows)==count+1, "参考臂行程与物臂不一致或基准不完整")
        return {start+i*delta:int(row[4]) for i,row in enumerate(self.rows)}


def load_object(path):
    """Only a completed single camera pass can supply encoder references."""
    path = Path(path).with_suffix(".csv")
    m = json.loads(path.with_suffix(".json").read_text(encoding="utf-8-sig"))
    require(isinstance(m,dict) and m.get("arm") in (None,"object") and
            m.get("linked") is True and m.get("aborted") is False and
            m.get("repeat") is False and m.get("stationary") is False,
            "仅可载入完整的单遍物臂联动记录。中断、重复、原位或参考臂记录不能作基准。")
    start,delta,count,offset = (m[k] for k in ("start_pulses","step_pulses","count","offset_pulses"))
    run = m["run"]
    require(all(type(v) is int for v in (start,delta,count,offset)) and delta and
            1<=count<=100000 and m["saved"]==count+1 and isinstance(run,str) and run.isalnum(),
            "物臂行程或保存张数不完整")
    with path.open(encoding="utf-8-sig",newline="") as f:
        reader = csv.reader(f)
        require(next(reader,None)==Report.columns,"请选自动保存的 step_scan 表格或配套 JSON")
        rows = list(reader)
    require(len(rows)==count+1,"物臂记录缺行或重复")
    # Independently verify each point against the camera acknowledgement log.
    with path.with_name(f"grating_{run}.csv").open(encoding="utf-8-sig",newline="") as f:
        events = list(csv.DictReader(f))
    done = [e for e in events if e["state"]=="DONE"]
    require(len(done)==len(rows) and events[-1]["state"]=="COMPLETE","物臂联动日志不完整")
    for i,(row,event) in enumerate(zip(rows,done)):
        target = start+i*delta
        require(len(row)==len(Report.columns) and row[0] in ("第1遍","物臂") and
                tuple(map(int,row[1:4]))==(i,target,target) and
                tuple(int(event[k]) for k in ("seq","pass","step","rawRdp","rawRde","originUm"))
                ==(i+1,1,i,target,int(row[4]),offset) and int(row[13])==0 and
                (i!=0 or int(row[4])==m["rde_start_baseline"]),f"物臂第 {i} 步与联动日志不一致")
        row[0] = "物臂"
    return ObjectRecord(path,run,start,delta,count,offset,tuple(map(tuple,rows)),not m.get("arm"))


def export_records(folder,records):
    require(records,"当前表格没有可保存的记录")
    name = datetime.now().strftime("扫描记录_手动_%Y%m%d_%H%M%S_%f.csv")
    path = folder / name
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(dir=folder,delete=False,mode="w",suffix=".tmp",
                                         encoding="utf-8-sig",newline="") as f:
            tmp = Path(f.name)
            writer = csv.writer(f)
            writer.writerow([*Report.columns,"基准光栅尺计数","批次号"])
            for run,row in records:
                writer.writerow([*row,int(row[4])-int(row[13]),run])
            f.flush()
            os.fsync(f.fileno())
        tmp.rename(path)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)
    return path


class Report:
    columns = ["行程","步","目标脉冲","电机脉冲","光栅尺计数","电机mm","光栅mm","偏差μm",
               "单步光栅计数","单步光栅μm","状态","微调前光栅计数","微调次数","与基准差计数","微调达标"]
    def __init__(self, folder, run, p):
        now = datetime.now()
        arm = p.get("arm")
        prefix = ARMS[arm]+"_" if arm else ""
        self.path = folder / f"step_scan_{prefix}{now:%Y%m%d_%H%M%S}_{run[:8]}.csv"
        self.meta = {"time":now.isoformat(timespec="seconds"),"run":run,"idn":"C\tIDN\tARIES\t1\t4\t4",
                     "step_mm":p["step"],"count":p["count"],"speed_table":p["speed"],
                     "settle_s":p["settle"],"return":p["do_return"],"fine_tune":p["fine"],
                     "tol_counts":p["tol"],"repeat":p["repeat"],"linked":p.get("linked",True),
                     "stationary":bool(p.get("stationary")),"repeat_diffs_cnt":[],"return_tune":None,
                     "aborted":True,"saved":0,"out_of_tolerance":0}
        if arm:
            self.meta["arm"] = arm
        self.steps = [[],[]]
        self.stream = self.path.open("x", newline="", encoding="utf-8-sig")
        self.writer = csv.writer(self.stream)
        self.writer.writerow(self.columns)
        self.stream.flush()

    def row(self, trip, i, target, reading, pre, tries, diff, ok, change, saved):
        rdp, rde, st = reading
        m = self.meta
        if not i:
            m["rde_start_baseline" if trip == 1 else "rde_repeat_start"] = rde
            m.setdefault("start_records",[]).append({
                "pass":trip,"rdp":rdp,"rde_before_tune":pre,"rde":rde,
                "baseline_rde":m["rde_start_baseline"],"diff_counts":diff,
                "tune_attempts":tries,"tune_ok":ok if m["fine_tune"] else None,
                "saved":saved})
        else:
            self.steps[trip-1].append(change/20)
            if trip == 2:
                m["repeat_diffs_cnt"].append(diff)
        if not ok:
            m["out_of_tolerance"] += 1
        if saved:
            m["saved"] += 1
        m.update(rdp_end=rdp,rde_end=rde)
        # Step zero is a measurement, never a displacement sample.
        row = (ARMS.get(m.get("arm"),f"第{trip}遍"),i,target,rdp,rde,f"{rdp/1000:.3f}",f"{rde/20000:.5f}",
               (rde-rdp*20)/20,change,"" if change is None else change/20,
               "C STR1 "+" ".join(map(str,st)),pre,tries,diff,int(ok))
        self.writer.writerow(row)
        self.stream.flush()
        return row

    def finish(self, error=None):
        self.stream.close()
        m = self.meta
        m.update(aborted=error is not None, error=str(error) if error else None)
        for prefix, values in zip(("scale","p2"),self.steps):
            for name, fn in (("mean",statistics.fmean),("min",min),("max",max),
                             ("std",statistics.pstdev),("sum",sum)):
                m[f"{prefix}_step_{name}_um"] = fn(values) if values else None
        diffs = list(map(abs,m["repeat_diffs_cnt"]))
        if m.get("arm")=="reference" and m.get("start_records"):
            diffs.insert(0,abs(m["start_records"][0]["diff_counts"]))
        m["repeat_abs_mean_cnt"] = statistics.fmean(diffs) if diffs else None
        m["repeat_abs_max_cnt"] = max(diffs,default=None)
        self.path.with_suffix(".json").write_text(json.dumps(m,ensure_ascii=False,indent=2),encoding="utf-8")
        text = f"已保存 {m['saved']} 张" if m["linked"] else f"完成 {len(self.steps[0])} 步"
        if self.steps[0]:
            text += (" · 单步均值 {scale_step_mean_um:.3f} μm，最小 {scale_step_min_um:.2f}，"
                     "最大 {scale_step_max_um:.2f}，σ {scale_step_std_um:.4f}，累计 {scale_step_sum_um:.3f} μm").format(**m)
        if diffs and self.steps[1]:
            text += (" · 第 2 遍均值 {p2_step_mean_um:.3f} μm，两遍同位置差平均 {repeat_abs_mean_cnt:.2f}，"
                     "最大 {repeat_abs_max_cnt} 计数").format(**m)
        if "rdp_end" in m:
            text += f" · 末位电机 {m['rdp_end']/1000:.3f} / 光栅 {m['rde_end']/20000:.5f} mm"
        if m["out_of_tolerance"]:
            text += f" · ✗ 超差 {m['out_of_tolerance']} 次"
        return text
