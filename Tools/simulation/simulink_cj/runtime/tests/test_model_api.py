"""验证生产适配层的零时初始化与端点时钟，不替代CJ数值一致性验证。"""
import ctypes as ct
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from model import Plant, Environment, NavInit, inspect_model


HEADER = r'''
#include "cj_model_api.h"
typedef CJModelOutput ExtY_CJ_Gazebo_Plant_T;
typedef struct { double pwm1,pwm2,pwm3,pwm4; CJModelEnvironment environment; CJModelNavInit nav_init; } Inputs;
typedef enum { MINOR_TIME_STEP, MAJOR_TIME_STEP } SimTimeStep;
typedef struct { struct {double stepSize0,t; SimTimeStep simTimeStep;} Timing; const char *error; } Model;
extern Inputs CJ_Gazebo_Plant_U;
extern CJModelOutput CJ_Gazebo_Plant_Y;
extern Model *CJ_Gazebo_Plant_M;
#define rtmGetT(m) ((m)->Timing.t)
#define rtmGetErrorStatus(m) ((m)->error)
void CJ_Gazebo_Plant_initialize(void);
void CJ_Gazebo_Plant_output(void);
void CJ_Gazebo_Plant_update(void);
'''
STUB = r'''
#include "CJ_Gazebo_Plant.h"
#include <string.h>
Inputs CJ_Gazebo_Plant_U;
CJModelOutput CJ_Gazebo_Plant_Y;
Model storage,*CJ_Gazebo_Plant_M=&storage;
static int init_calls,output_calls,update_calls,major_calls,sample_calls;
static double sampled_motor;
int probe_init(void){return init_calls;}
int probe_output(void){return output_calls;}
int probe_update(void){return update_calls;}
int probe_major(void){return major_calls;}
int probe_samples(void){return sample_calls;}
double probe_sampled_motor(void){return sampled_motor;}
void CJ_Gazebo_Plant_initialize(void){
 ++init_calls; memset(&CJ_Gazebo_Plant_U,0,sizeof(CJ_Gazebo_Plant_U));
 storage.Timing.stepSize0=.001; storage.Timing.t=0; storage.Timing.simTimeStep=MAJOR_TIME_STEP;
}
void CJ_Gazebo_Plant_output(void){
 ++output_calls;
 if(storage.Timing.simTimeStep==MAJOR_TIME_STEP)++major_calls;
 if(storage.Timing.simTimeStep==MAJOR_TIME_STEP && ((int)(storage.Timing.t*1000+.5))%10==0){
  ++sample_calls;sampled_motor=CJ_Gazebo_Plant_U.pwm1;
 }
 CJ_Gazebo_Plant_Y.state[24]=CJ_Gazebo_Plant_U.nav_init.position_ned_m[0]+storage.Timing.t;
 CJ_Gazebo_Plant_Y.state[25]=CJ_Gazebo_Plant_U.pwm1;
 CJ_Gazebo_Plant_Y.atmosphere[2]=CJ_Gazebo_Plant_U.environment.pressure_Pa;
}
void CJ_Gazebo_Plant_update(void){++update_calls;storage.Timing.t+=.001;}
'''


class ModelApiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix='cj-model-api-')
        cls.directory = Path(cls.temp.name)
        (cls.directory/'CJ_Gazebo_Plant.h').write_text(HEADER)
        (cls.directory/'stub.c').write_text(STUB)
        cls.library = cls.directory/'libfixture.so'
        subprocess.run(['cc', '-std=c11', '-shared', '-fPIC', '-Wl,-Bsymbolic',
                        '-I', str(ROOT), '-I', str(cls.directory), str(ROOT/'cj_model_api.c'),
                        str(cls.directory/'stub.c'), '-lm', '-o', str(cls.library)], check=True, capture_output=True)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_no_hidden_update_and_inputs_before_first_output(self):
        # 每个用例使用不同DSO文件，符合每进程一次初始化的状态约束。
        library = self.directory/'libclock.so'
        shutil.copyfile(self.library, library)
        probe = ct.CDLL(str(library))
        inspect_model(library)
        self.assertEqual(probe.probe_init(), 0)
        self.assertEqual(probe.probe_output(), 0)
        nav = NavInit((ct.c_double*3)(7, 0, -2), (ct.c_double*3)(0, 0, 0),
                      (ct.c_double*4)(1, 0, 0, 0), (ct.c_double*3)(0, 0, 0),
                      (ct.c_double*3)(32, 119, 4))
        env = Environment((ct.c_double*3)(0, 0, 9.8), (ct.c_double*3)(0, 0, 0),
                          288., 100000., 1.2, 340., (ct.c_double*15)(*([0.]*15)))
        plant = Plant(library)
        row = plant.initialize(nav, (.2, 0, 0, 0), env)
        self.assertEqual(plant.time_ns, 0)
        self.assertEqual(probe.probe_update(), 0)
        self.assertEqual(row['state.x_n_m'], 7.)
        self.assertEqual(row['state.y_n_m'], .2)
        self.assertEqual(row['atmosphere.AirPressure_Pa'], 100000.)
        for i in range(4):
            row = plant.advance((.2, 0, 0, 0), env)
        self.assertEqual(plant.time_ns, 4_000_000)
        self.assertEqual(probe.probe_update(), 4)
        self.assertEqual(probe.probe_major(), 4)
        self.assertEqual(probe.probe_output(), 8)
        self.assertAlmostEqual(row['state.x_n_m'], 7.004)
        row = plant.advance((.3, 0, 0, 0), env)
        self.assertEqual(probe.probe_major(), 5)
        self.assertEqual(probe.probe_output(), 10)
        self.assertEqual(probe.probe_update(), 5)
        self.assertEqual(row['state.y_n_m'], .3)
        # 未来10ms边界尚未取得新控制，MINOR端点不能提前提交旧油门。
        probe.probe_sampled_motor.restype = ct.c_double
        for _ in range(5):
            plant.advance((.3, 0, 0, 0), env)
        self.assertEqual(plant.time_ns, 10_000_000)
        self.assertEqual(probe.probe_samples(), 1)
        self.assertEqual(probe.probe_sampled_motor(), .2)
        plant.evaluate((0, 0, 0, 0), env)
        self.assertEqual(probe.probe_samples(), 1)
        plant.prepare((0, 0, 0, 0), env)
        plant.prepare((0, 0, 0, 0), env)
        self.assertEqual(probe.probe_samples(), 2)
        self.assertEqual(probe.probe_sampled_motor(), 0.)
        plant.advance((0, 0, 0, 0), env)
        self.assertEqual(probe.probe_samples(), 2)
        with self.assertRaises(RuntimeError):
            plant.initialize(nav, (0, 0, 0, 0), env)

    def test_reject_legacy_library_before_initialize(self):
        legacy = ROOT.parent/'g2/build_wind/libcj_g2_plant.so'
        if not legacy.is_file():
            self.skipTest('当前没有历史G2构建库')
        with self.assertRaisesRegex(ValueError, '新环境ABI'):
            inspect_model(legacy)


if __name__ == '__main__':
    unittest.main()
