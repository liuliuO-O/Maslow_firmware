"""四带离线工具的独立几何、测量误差和路径格式检查。"""
import csv
from dataclasses import replace
from math import hypot, radians
from pathlib import Path
import tempfile
import unittest

from spider_geometry import (Cable, check_measurements, diagonal_center, estimate,
                             inspect_path, lengths, model, segments)

ROOT = Path(__file__).resolve().parents[3]


class SpiderGeometryTest(unittest.TestCase):
    def test_estimate_four_belts_and_jacobian(self):
        for fixed in (False, True):
            cables = [replace(c, h=10+i*12, weight=1+i, zero=i-2)
                      for i, c in enumerate(model(fixed=fixed)[0])]
            for angle in (-5, 0, 3):
                yaw = radians(angle)
                for x in range(-500, 501, 100):
                    for y in range(-300, 301, 100):
                        actual = lengths(cables,(x,y),yaw)
                        pos, res = estimate(cables, actual, yaw)
                        self.assertLess(hypot(x-pos[0],y-pos[1]), 1e-5)
                        self.assertLess(max(map(abs,res)), 1e-5)
                        for c in cables:
                            l, jx, jy = c.evaluate((x,y),yaw)
                            for dx,dy,j in ((.001,0,jx),(0,.001,jy)):
                                difference = c.evaluate((x+dx,y+dy),yaw)[0]-l
                                self.assertAlmostEqual(difference/.001,j,delta=2e-6)

    def test_singular_limits_bad_observations(self):
        with self.assertRaises(ValueError):
            estimate([Cable(900,0,0,140.25,30)]*4, [700]*4)
        with self.assertRaises(ValueError):
            diagonal_center([(0,800), (10,800), (0,0), (850,0)])
        for bad in (float("nan"),0,2489):
            with self.assertRaises(ValueError):
                estimate(model()[0],[800,800,bad,800])
        c = Cable(10,0,0,140.25,30)
        with self.assertRaises(ValueError):
            c.span((-500,0),(500,0))
        self.assertAlmostEqual(c.span((-500,200),(500,200))[0],29.75)
        with self.assertRaises(ValueError):
            replace(c,lo=700,hi=600)

    def test_holdout_csv_uses_external_reference(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "holdout.csv"
            cables = model(fixed=True)[0]
            truth = lengths(cables,(125,-215),radians(4))
            with p.open("w",newline="",encoding="utf8") as stream:
                writer=csv.writer(stream)
                writer.writerow(["x","y","yaw_deg","TL","TR","BL","BR"])
                writer.writerow([126,-215,4,*truth])
            result=check_measurements(p,cables)
            self.assertAlmostEqual(result["外测XY_RMS_mm"],1.,places=5)
            self.assertLess(result["四带内残差_RMS_mm"],1e-5)
            fault=list(truth)
            fault[0]+=8
            _,res=estimate(cables,fault,radians(4))
            self.assertGreater(max(map(abs,res)),1)

    def test_fixed_outlets_fitted_with_radial_model(self):
        # 两种几何在中心重合。离开中心后故意用错误模型反算，检查非零残差的迭代终止。
        ca,scale=model()
        cb,_=model(fixed=True)
        path=(ROOT/"diagnostics/precision_all.nc").read_text(encoding="utf-8-sig")
        for angle in (0,3,-3):
            errors=[]
            for line,_,p in segments(path,(0,0),scale):
                estimate_a,residual=estimate(ca,lengths(cb,p,radians(angle)))
                self.assertEqual(len(residual),4)
                errors.append(hypot(p[0]-estimate_a[0],p[1]-estimate_a[1]))
            self.assertEqual(len(errors),510)
            self.assertGreater(max(errors),.1)

    def test_unsupported_motion_is_an_error(self):
        for cmd in ["G91", "G2 X10 Y10 I10", "G01 X0 Y0", "M3", "G0 X10 Y0 A20", "G01 F0"]:
            with self.assertRaises(ValueError):
                list(segments("G21\nG90\nG94\n"+cmd, (0,0), (1,1)))

    def test_reference_nc_and_sample_yaml(self):
        nc=(ROOT/"diagnostics/precision_all.nc").read_text(encoding="utf-8-sig")
        for fixed in [True,False]:
            cables,scale=model(fixed=fixed)
            report=inspect_path(nc,cables,scale,(0,0),0)
            self.assertEqual(report["运动段"],510)
            self.assertEqual(report["越界段"],0)
        try:
            import yaml
        except ImportError:
            self.skipTest("读取配置需安装 PyYAML")
        config=ROOT/"FluidNC/data/maslow.yaml"
        cables,scale=model(config)
        report=inspect_path(nc,cables,scale,(0,0),0)
        self.assertEqual(report["越界段"],0)
        self.assertEqual(report["首处"],[])
        self.assertEqual(report["有效几何段范围_mm"]["BL"][1],854.24)
        for length in lengths(cables,(0,0),0):
            self.assertAlmostEqual(length,hypot(500,500)-140.25-10)
        tight=[replace(c,hi=500) for c in cables]
        self.assertEqual(inspect_path(nc,tight,scale,(0,0),0)["越界段"],510)
        with self.assertRaises(ValueError):
            model(config,fixed=True)
        with self.assertRaises(ValueError):
            model(config,survey={})


if __name__ == "__main__":
    unittest.main()
