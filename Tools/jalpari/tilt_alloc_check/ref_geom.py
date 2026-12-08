"""Reference for check.py: the sim's Python allocator on rev G.14 geometry with the ICD (V-5) CG.

"""
import json, os, sys, copy
import numpy as np
import importlib.util

# MATE27 checkout on the sim branch (whydidkatttapakillbahubali) and the jalpari-2027-context checkout
SIM = os.environ.get('JALPARI_SIM', os.path.expanduser('~/MATE27-whydidkatttapakillbahubali/jalpari_sim'))
CONTEXT = os.environ.get('JALPARI_CONTEXT', os.path.expanduser('~/jalpari-2027-context'))
VEC = os.path.join(SIM, 'jalpari_sim', 'vectored')
spec = importlib.util.spec_from_file_location("vectored", os.path.join(VEC, "__init__.py"),
                                              submodule_search_locations=[VEC])
vectored = importlib.util.module_from_spec(spec); sys.modules["vectored"] = vectored; spec.loader.exec_module(vectored)
from vectored.geometry import Geometry
from vectored.allocator import VectoredAllocator
from vectored.t200 import T200

G14 = os.path.join(CONTEXT, 'models', 'sim-revG14', 'jalpari_params.json')
G9 = os.path.join(SIM, 'data', 'melvin', 'jalpari_params.json')
CG_FWD = np.array([0.0589, 0.0001, 0.1252])     # ICD V-5, arms forward
CG_STOW = np.array([-0.0119, 0.0001, 0.1215])   # ICD V-5, arms stowed


class G14Geometry(Geometry):
    """Bala's class, but thrusters/joints from G.14 in his topic order (RF RA LF LA bow stern) and CG from the ICD."""
    def __init__(self, cg=CG_FWD):
        p = json.load(open(G14))
        g9 = json.load(open(G9))
        order = ['thruster_RF', 'thruster_RA', 'thruster_LF', 'thruster_LA', 'thruster_bow', 'thruster_stern']
        byname = {t['name']: t for t in p['thrusters']}
        q = copy.deepcopy(g9)                     # G.9 link table only to satisfy the loader; CG overridden below
        q['thrusters'] = [byname[n] for n in order]
        tj = {j['name']: j for j in p['joints'] if j['name'].startswith('tilt')}
        q['joints'] = [tj[j['name']] if j['name'] in tj else j for j in q['joints']]
        super().__init__(q)
        shift = self.cg - np.asarray(cg, float)
        self.cg = np.asarray(cg, float)
        for c in self.corners:
            c['p'] = c['p'] + shift
        for f in self.fixed:
            f['p'] = f['p'] + shift
        self._fixed_cols = [self._col(f['p'], f['a']) for f in self.fixed]
