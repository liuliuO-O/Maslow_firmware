"""Spider 四带离线复算。仅处理二维绝对坐标的 G00/G01 文件，不发送指令。
--config 读取 Maslow YAML。--survey 读独立测量 JSON，格式见 07_实施与验证计划。
--demo 为 1800×1200 mm 合成框架，不代表装机。路径起点要求另行指定或显式选中心。
"""
from argparse import ArgumentParser
import csv
from dataclasses import dataclass
import json
from math import cos, hypot, isfinite, radians, sin, sqrt
from pathlib import Path
import re
from typing import Optional

NAMES = ("TL", "TR", "BL", "BR")
STOCK = (10000 - 44) / 4
NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)"


def finite(value):
    if isinstance(value, bool):
        raise ValueError("数值不能是布尔值")
    v = float(value)
    if not isfinite(v):
        raise ValueError("出现非有限数值")
    return v


def diagonal_center(points):
    tl, tr, bl, br = points
    if not (tl[0] < tr[0] and bl[0] < br[0] and tl[1] > bl[1] and tr[1] > br[1] and
            max(abs(bl[0]), abs(bl[1]), abs(br[1])) <= .1):
        raise ValueError("锚点顺序、原点或底边方向无效")
    for p, q in ((tl, tr), (tr, br), (br, bl), (bl, tl)):
        if not 500 <= hypot(p[0]-q[0], p[1]-q[1]) <= 5500:
            raise ValueError("边长超出固件校验范围")
    x, y = tr[0]-bl[0], tr[1]-bl[1]
    a, b = br[0]-tl[0], br[1]-tl[1]
    dx, dy = tl[0]-bl[0], tl[1]-bl[1]
    det = x*b-y*a
    if det == 0:
        raise ValueError("对角线平行")
    t, u = (dx*b-dy*a)/det, (dx*y-dy*x)/det
    if not (0 < t < 1 and 0 < u < 1):
        raise ValueError("对角线不在框内相交")
    return bl[0]+t*x, bl[1]+t*y


@dataclass(frozen=True)
class Cable:
    x: float  # 以框架对角交点为原点的锚点坐标
    y: float
    h: float
    arm: float
    end: float
    outlet: Optional[tuple] = None  # 机身坐标系的固定出口，空值表示随动
    zero: float = 0.0
    lo: float = 0.0
    hi: float = STOCK
    weight: float = 1.0

    def __post_init__(self):
        values = (self.x, self.y, self.h, self.arm, self.end, self.zero, self.lo, self.hi, self.weight)
        if not all(isfinite(v) for v in values) or not (0 <= self.lo < self.hi <= STOCK and
                self.arm > 0 and self.end >= 0 and self.weight > 0):
            raise ValueError("带长、出口、权重或余量无效")
        if self.outlet is not None and (len(self.outlet) != 2 or not all(isfinite(v) for v in self.outlet)):
            raise ValueError("固定出口应为两个有限坐标")

    def effective(self, yaw):
        if self.outlet is None:
            return self.x, self.y, self.end+self.arm
        bx, by = self.outlet
        c, s = cos(yaw), sin(yaw)
        return self.x-c*bx+s*by, self.y-s*bx-c*by, self.end

    def evaluate(self, p, yaw=0.0):
        x, y, offset = self.effective(yaw)
        dx, dy = p[0]-x, p[1]-y
        distance = hypot(dx, dy)
        run = distance-offset
        if not (run > 0 and isfinite(run)):
            raise ValueError("进入出口或端头内圈")
        length = hypot(run, self.h)
        k = (run/length)/distance
        return length+self.zero, dx*k, dy*k

    def span(self, p, q, yaw=0.0):
        # 航向和高度恒定时，线段的最短带长取在垂足或端点，最大值必在端点。
        x, y, _ = self.effective(yaw)
        dx, dy = q[0]-p[0], q[1]-p[1]
        norm = dx*dx+dy*dy
        t = min(1.0, max(0.0, ((x-p[0])*dx+(y-p[1])*dy)/norm)) if norm else 0.0
        near = self.evaluate((p[0]+t*dx, p[1]+t*dy), yaw)[0]
        far = max(self.evaluate(p, yaw)[0], self.evaluate(q, yaw)[0])
        return near, far


def lengths(cables, p, yaw=0.0):
    return tuple(c.evaluate(p, yaw)[0] for c in cables)


def estimate(cables, measured, yaw=0., seed=(0., 0.)):
    """已知航向，求四带加权最小二乘坐标和带长残差。拒绝病态矩阵和越界测量。"""
    if len(cables) != 4 or len(measured) != 4 or not isfinite(yaw):
        raise ValueError("需要四带和有效的航向")
    if any(not c.lo < v < c.hi for c, v in zip(cables, measured)):
        raise ValueError("观测带长越界")
    point = tuple(map(finite, seed))

    def loss(p):
        return sum(c.weight*(v-e)**2 for c, v, e in zip(cables, measured, lengths(cables, p, yaw)))

    for _ in range(50):
        a = b = d = u = v = 0.
        for c, m in zip(cables, measured):
            value, jx, jy = c.evaluate(point, yaw)
            a += c.weight*jx*jx
            b += c.weight*jx*jy
            d += c.weight*jy*jy
            u += c.weight*jx*(m-value)
            v += c.weight*jy*(m-value)
        determinant = a*d-b*b
        if not determinant > 1e-12*(a+d)**2:
            raise ValueError("定位雅可比矩阵接近奇异")
        dx, dy = (u*d-b*v)/determinant, (a*v-b*u)/determinant
        # 坐标增量小于 0.00001 mm 即停止，约为一个编码计数的千分之一。
        # 有实测残差时，继续下降的目标差可能小于浮点消减误差。仍须返回独立残差。
        if hypot(dx, dy) < 1e-5:
            expected = lengths(cables, point, yaw)
            if any(not c.lo < e < c.hi for c, e in zip(cables, expected)):
                raise ValueError("定位结果超出可用行程")
            return point, tuple(m-e for m, e in zip(measured, expected))
        previous = loss(point)
        for n in range(20):
            trial = point[0]+dx/2**n, point[1]+dy/2**n
            try:
                cost = loss(trial)
            except ValueError:
                continue
            if cost < previous:
                point = trial
                break
        else:
            raise ValueError("残差未下降")
    raise ValueError("四带定位未收敛")


def model(config=None, survey=None, fixed=False):
    if config:
        import yaml
        data = yaml.safe_load(config.read_text(encoding="utf-8-sig"))
        k = data["kinematics"]["MaslowKinematics"]
        if k["fixedZ"] is not True:
            raise ValueError("此工具仅支持固定机身高度")
        h = finite(data["Maslow_spoilboardThickness"])+finite(data["Maslow_workThickness"])
        points = [tuple(finite(k[n.lower()+i]) for i in "XYZ") for n in NAMES]
        arm, end = finite(k["armLength"]), finite(k["beltEndExtension"])
        scale = tuple(finite(data["Maslow_Scale_"+i]) for i in "XY")
        if min(scale) <= 0:
            raise ValueError("比例必须为正")
    else:
        points = [(0,1200,0), (1800,1200,0), (0,0,0), (1800,0,0)]
        arm, end, h, scale = 140.25, 10., 0., (1., 1.)
    cx, cy = diagonal_center(points)
    cables = []
    if survey is not None and set(survey) != set(NAMES):
        raise ValueError("测量文件必须逐角给出 TL、TR、BL、BR")
    for name, (ax, ay, z) in zip(NAMES, points):
        x, y = ax-cx, ay-cy
        kw = {}
        if config:
            kw["lo"] = finite(data.get("Maslow_"+name+"_Min_mm",0))
            kw["hi"] = finite(data.get("Maslow_"+name+"_Max_mm",STOCK))
            if not 0 <= kw["lo"] < kw["hi"] <= STOCK:
                raise ValueError("配置中的逐角行程无效")
        if survey is not None:
            item = survey[name]
            if set(item)-{"outlet","zero","lo","hi","weight","end"}:
                raise ValueError("未知测量字段 "+name)
            # 实测余量可以缩小可用范围，不允许放宽固件已设的限制。
            measured = {key: finite(item[key]) for key in ("zero", "lo", "hi", "weight")}
            if not 0 <= measured["lo"] < measured["hi"] <= STOCK:
                raise ValueError("实测行程无效 "+name)
            measured["lo"] = max(kw.get("lo",0.),measured["lo"])
            measured["hi"] = min(kw.get("hi",STOCK),measured["hi"])
            kw = measured
            if fixed:
                kw["outlet"] = tuple(map(finite, item["outlet"]))
            extension = finite(item["end"])
        else:
            extension = end
            if fixed:
                if config:
                    raise ValueError("固定出口必须输入机体系实测向量")
                length = hypot(x,y)
                kw["outlet"] = (x*arm/length, y*arm/length)
        cables.append(Cable(x,y,z+h,arm,extension,**kw))
    return cables, scale


def segments(text, origin, scale):
    """只接受当前 precision_all.nc 子集。不能静默忽略相对模式、圆弧或偏移。"""
    position = tuple(finite(v)*s for v, s in zip(origin, scale))
    modes, feed = set(), None
    for line, source in enumerate(text.splitlines(), 1):
        code = source.strip().upper()
        if not code or re.fullmatch(r"\([^()]*\)", code):
            continue
        if code in ("G21", "G90", "G94"):
            modes.add(code)
            continue
        if re.fullmatch(r"G0?4\s+P"+NUMBER, code) and finite(code.split("P")[1]) >= 0:
            continue
        rate = re.fullmatch(r"G0?1\s+F("+NUMBER+")", code)
        if rate and finite(rate[1]) > 0:
            feed = finite(rate[1])
            continue
        motion = re.fullmatch(r"G0?([01])\s+X("+NUMBER+r")\s+Y("+NUMBER+")", code)
        if not motion or len(modes) != 3 or (motion[1] == "1" and feed is None):
            raise ValueError(f"第 {line} 行指令或模式不支持，停止复算")
        target = (finite(motion[2])*scale[0], finite(motion[3])*scale[1])
        yield line, position, target
        position = target


def inspect_path(text, cables, scale, origin, yaw):
    low, high = [float("inf")]*4, [float("-inf")]*4
    bad, focus, count = [], {}, 0
    for line, start, end in segments(text, origin, scale):
        count += 1
        violations = []
        for i, c in enumerate(cables):
            try:
                near, far = c.span(start, end, yaw)
            except ValueError:
                violations.append(NAMES[i]+"内圈")
                continue
            low[i], high[i] = min(low[i], near), max(high[i], far)
            if not c.lo < near <= far < c.hi:
                violations.append(NAMES[i])
        if violations:
            bad.append((line, violations))
        if line in (82,84,88,89) and not any("内圈" in e for e in violations):
            focus[line] = [round(v,3) for v in lengths(cables,end,yaw)]
    if not count:
        raise ValueError("文件不含受支持的移动")
    return {"运动段":count, "越界段":len(bad), "首处":bad[:1],
            "有效几何段范围_mm":{n:[round(a,3),round(b,3)] if isfinite(a+b) else None
                              for n,a,b in zip(NAMES,low,high)}, "关注行末端_mm":focus}


def check_measurements(path, cables):
    """CSV 的 x,y 是独立量具实测的物理坐标，既不乘机器比例，也不用作估计初值。"""
    errors, residuals, external, worst = [], [], [], (0., 0)
    with path.open(encoding="utf-8-sig", newline="") as stream:
        data = csv.DictReader(stream)
        if data.fieldnames != ["x","y","yaw_deg",*NAMES]:
            raise ValueError("CSV 表头应为 x,y,yaw_deg,TL,TR,BL,BR")
        for line, row in enumerate(data, 2):
            if None in row:
                raise ValueError("CSV 列数不一致")
            xy = finite(row["x"]), finite(row["y"])
            yaw = radians(finite(row["yaw_deg"]))
            values = [finite(row[n]) for n in NAMES]
            pos, residual = estimate(cables,values,yaw)
            err = hypot(pos[0]-xy[0], pos[1]-xy[1])
            worst = max(worst,(err,line))
            errors.append(err)
            residuals.extend(residual)
            external.append([v-e for v,e in zip(values,lengths(cables,xy,yaw))])
    if not errors:
        raise ValueError("CSV 无观测")
    rms = lambda xs: sqrt(sum(x*x for x in xs)/len(xs))
    return {"观测数":len(errors), "外测XY_RMS_mm":rms(errors), "最大XY误差_mm及行号":worst,
            "四带内残差_RMS_mm":rms(residuals),
            "按外测位姿计算各带_RMS_mm":dict(zip(NAMES, map(rms, zip(*external))))}


def main():
    parser = ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo",action="store_true")
    source.add_argument("--config",type=Path)
    parser.add_argument("--survey",type=Path)
    parser.add_argument("--fixed",action="store_true")
    parser.add_argument("--nc",type=Path)
    parser.add_argument("--start",type=float,nargs=2)
    parser.add_argument("--yaw-deg",type=float)
    parser.add_argument("--observations",type=Path)
    args = parser.parse_args()
    if not (args.nc or args.observations):
        parser.error("至少指定 --nc 或 --observations")
    if args.nc and (args.start is None or (args.fixed and args.yaw_deg is None)):
        parser.error("路径要给出 --start X Y，固定出口还需指定 --yaw-deg")
    if args.demo and (args.survey or args.observations):
        parser.error("合成示例不得套用实测数据")
    survey = json.loads(args.survey.read_text(encoding="utf-8-sig")) if args.survey else None
    cables, scale = model(args.config,survey,args.fixed)
    report = {"模型":"固定出口" if args.fixed else "随动出口",
              "依据":"合成示例" if args.demo else ("配置和测量" if survey else "配置行程，缺省为未扣余量的物料上界"),
              "限制":"仅检验带长几何，不代表设备可运行或画图精度合格"}
    bad = False
    if args.nc:
        yaw = radians(finite(args.yaw_deg or 0.))
        report["路径"] = inspect_path(args.nc.read_text(encoding="utf-8-sig"),cables,scale,args.start,yaw)
        bad = bool(report["路径"]["越界段"])
    if args.observations:
        report["定位"] = check_measurements(args.observations,cables)
    print(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2))
    return 2 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())

