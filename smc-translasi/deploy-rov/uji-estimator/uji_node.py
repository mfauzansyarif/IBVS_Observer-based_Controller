import os as _os; DEP = _os.path.abspath(_os.path.join(_os.path.dirname(__file__), '..'))  # folder deploy-rov
import sys, types, numpy as np
from unittest.mock import MagicMock
class Node: pass
for m in ['rclpy','rclpy.node','rclpy.qos','apriltag_msgs','apriltag_msgs.msg','geometry_msgs','geometry_msgs.msg','std_msgs','std_msgs.msg',
          'mavros_msgs','mavros_msgs.msg','rcl_interfaces','rcl_interfaces.msg','sensor_msgs','sensor_msgs.msg','cv_bridge']:
    sys.modules[m] = MagicMock()
sys.modules['rclpy.node'].Node = Node
import shutil, os
os.makedirs('/tmp/ujn/ibvs_smc', exist_ok=True)
for f in ['control.py','ibvs_smc_node.py','estimator_pos.py','__init__.py']:
    shutil.copy(DEP+'/ibvs_smc/ibvs_smc/'+f, '/tmp/ujn/ibvs_smc/'+f)
shutil.copy('/tmp/uj/baru/parameter.py', '/tmp/ujn/ibvs_smc/parameter.py')
sys.path.insert(0, '/tmp/ujn')
from ibvs_smc.ibvs_smc_node import IBVSRCController
from ibvs_smc.control import IBVS_Controller
T = [100.0]
def mk(params, mode='smc', hb=20):
    n = IBVSRCController.__new__(IBVSRCController)
    vals = {}
    n.declare_parameter = lambda k, d: vals.setdefault(k, params.get(k, d))
    n.get_parameter = lambda k: types.SimpleNamespace(value=vals[k])
    logs = []
    lg = types.SimpleNamespace(info=lambda s: logs.append(('I', s)), warn=lambda s: logs.append(('W', s)), error=lambda s: logs.append(('E', s)))
    n.get_logger = lambda: lg
    n.create_subscription = MagicMock(); pubs=[]
    n.create_publisher = lambda *a: types.SimpleNamespace(publish=lambda m: pubs.append(list(m.data)))
    n.get_node_time_sec = lambda: T[0]
    n.controller_mode = mode; n.heave_bias = hb
    n.controller = IBVS_Controller(shared=None, N=4, matrix_3d=True, use_dls=True)
    n.setup_estimator_zia()
    return n, logs, pubs
n, logs, _ = mk({})
n.apply_estimator_zia()
assert n.controller.komp_Fd is None and n.controller.v_luar is None and n.controller.model_luar is None
assert n.create_subscription.call_count == 0
print("default: semua mati, tidak subscribe topik estimator. log:", logs[-1][1])
n, logs, _ = mk({'est_komp': True})
print("est_komp tanpa skala ->", [l for l in logs if l[0]=='E'][0][1]); assert not n.est_komp
n, logs, pubs = mk({'est_komp': True, 'est_skala': [0.25,0.25,0.25], 'est_kecepatan': True})
F = types.SimpleNamespace(vector=types.SimpleNamespace(x=20.0, y=-4.0, z=2.0))
V = types.SimpleNamespace(twist=types.SimpleNamespace(linear=types.SimpleNamespace(x=0.1, y=0.0, z=-0.05)))
S = lambda d: types.SimpleNamespace(data=d)
n.cb_est_Fd(F); n.cb_est_v(V); n.cb_est_st(S('ok')); n.apply_estimator_zia()
print("status ok, F_d [20,-4,2] N nyata, skala 0.25, batas 3 -> komp", n.controller.komp_Fd, "v", n.controller.v_luar)
assert np.allclose(n.controller.komp_Fd, [3.0, -1.0, 0.5])
n.cb_est_st(S('tag_hilang')); n.apply_estimator_zia(); assert n.controller.komp_Fd is None and n.controller.v_luar is None
print("status tag_hilang -> dimatikan sementara:", logs[-1][1])
n.cb_est_st(S('ok')); T[0] += 0.5; n.apply_estimator_zia(); assert n.controller.komp_Fd is None
print("data basi 0.5 s -> dimatikan sementara")
T[0] += 0.01; n.cb_est_Fd(F); n.cb_est_v(V); n.cb_est_st(S('ok')); n.apply_estimator_zia(); assert n.controller.komp_Fd is not None
print("data segar lagi -> dipakai lagi:", logs[-1][1])
n, logs, _ = mk({'est_komp': True, 'est_skala': [0.25,0.25,0.25]}, mode='classic'); assert not n.est_komp
print("controller classic ->", [l for l in logs if l[0]=='E'][0][1])
n, logs, _ = mk({'est_model': True, 'est_skala': [0.25,0.25,0.25]})
print("est_model: M perintah =", n.controller.model_luar['M'])
# komp tidak masuk ke sumbu dengan C kecil tapi rho 0
n, logs, _ = mk({'est_komp': True, 'est_skala': [0.25,0.25,0.25]})
n.controller.smc_C=np.array([.5,.001,.001,0,0,0]); n.controller.smc_rho=np.array([3.,0,0,0,0,0])
n.cb_est_Fd(F); n.cb_est_v(V); n.cb_est_st(S('ok')); n.apply_estimator_zia()
print("tahap 1 (C sway/heave 0,001, rho 0): komp =", n.controller.komp_Fd); assert np.allclose(n.controller.komp_Fd,[3,0,0])
