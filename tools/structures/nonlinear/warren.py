"""Fixed-stage Warren sensitivity. Use a single pose across all four loads."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from corotational import Frame, norm

AREA = np.pi*(.007**2-.005**2)
I = np.pi/4*(.007**4-.005**4)
E = 15e9


def arm(q, base):
    lengths = [.030, .080, .088, .088, .088, .046]
    transform = base.copy()
    center = np.zeros(3)
    for i, length in enumerate(lengths):
        step = -length*transform[:3, 1]
        center += length*(transform[:3, 3]+step/2)
        transform[:3, 3] += step
        if i < 5:
            transform[:3, :3] = transform[:3, :3] @ Rotation.from_euler("yxxxy"[i], q[i], degrees=True).as_matrix()
    return center/sum(lengths)


def stage(base, n):
    height = .15*np.sqrt(3)
    nodes = list(np.array([[-.3,0,0],[-.15,height,0],[0,0,0],[.15,height,0]])+[0,.19,.11])
    edges, offsets = [], []
    weights = [0.]*4
    for a,b in [(0,1),(1,2),(0,2),(1,3),(2,3)]:
        axis = (nodes[b]-nodes[a])/.30
        stations = list(np.linspace(.03,.27,n+1))
        if (a,b) == (0,2):
            distance = (base[:3,3]-nodes[a])@axis
            assert .03 < distance < .27
            stations.append(distance)
            stations.sort()
        start = a
        for i, (x,y) in enumerate(zip(stations, stations[1:])):
            end = b if i == len(stations)-2 else len(nodes)
            if end != b:
                nodes.append(nodes[a]+axis*y)
                weights.append(0.)
                if (a,b)==(0,2) and y == distance:
                    clamp = end
            edges.append([start,end])
            offsets.append([axis*(.03 if start==a else 0),axis*(-.03 if end==b else 0)])
            for j in (start,end):
                weights[j] += (y-x)*AREA*700/2
            start = end
    frame = Frame(nodes, edges, [0], E*AREA, E*I, E*2*I/2.6, offsets)
    gravity = np.zeros((len(nodes),6))
    gravity[:,1] = -9.81*np.array(weights)
    return frame, gravity, clamp


def study(fraction, n, steps, masses):
    keys = json.loads(Path("src/Motus.Construction/Bamboo/BambooTrussDefaultPlan.json").read_text())["Keys"]
    start, end = keys[84:86]
    assert end["BaseOn"] == "placed-AM" and end["Base"] == "L" and start["Hold"] == end["Hold"] == 0
    base = np.array(end["BaseWorld"]).reshape(4,4)
    q0, q1 = np.array(start["Q"]), np.array(end["Q"])
    center = arm(q0+fraction*(q1-q0),base)
    frame, gravity, clamp = stage(base,n)
    rows = []
    for mass in masses:
        force = np.array([0.,-9.81*mass,0.])
        for linear in (True,False):
            q,r = frame.solve(gravity,steps=steps,linear=linear,
                              eccentric=(clamp,center-frame.x[clamp],force))
            dl, a = frame.linear_strain(q) if linear else frame.strain(q[frame.edges])
            moments = 2*E*I*(2*a[:,:,1:]+a[:,::-1,1:])/frame.length[:,None,None]
            stress = abs(E*dl/frame.length)+norm(moments).max(axis=1)*.007/I
            u = norm(q[:,:3]).max()
            print("balance",r[0,:3]+force+gravity[:,:3].sum(axis=0))
            assert norm(r[0,:3]+force+gravity[:,:3].sum(axis=0)) < 1e-4
            rows.append(dict(kg=mass,linear=linear,peak_mm=u*1000,stress_MPa=stress.max()/1e6,
                             reaction_N=r[0,:3].tolist(),moment_Nm=r[0,3:].tolist(),
                             above_5mm=bool(u>.005),elements=n,steps=1 if linear else steps))
            print(json.dumps(rows[-1]),flush=True)
    return rows


if __name__ == "__main__":
    import sys
    path = Path(sys.argv[1])
    peak = max(json.loads(path.read_text())["Peaks"],key=lambda p:p["TranslationM"])
    assert (peak["Placement"],peak["KeyIndex"],peak["LoadState"],peak["RobotMassKg"]) == ("MD",85,0,15)
    u = peak["SegmentFraction"]
    assert 0 <= u <= 1
    print("Fixed MD fraction",u,"staged Motus bound (mm)",1000*peak["TranslationM"])
    # Optional paired check for evidence produced by the staged C# experiment.
    if len(sys.argv) > 2:
        reference = json.loads(Path(sys.argv[2]).read_text())
        point = reference["point"]
        plan = json.loads(Path("src/Motus.Construction/Bamboo/BambooTrussDefaultPlan.json").read_text())
        base = np.array(plan["Keys"][85]["BaseWorld"]).reshape(4,4)
        frame, loads, clamp = stage(base, 8)
        assert point["MemberId"] == "AM"
        assert abs(point["T"] - (frame.x[clamp,0]+.27)/.24) < 1e-10
        loads[clamp] += [point[key] for key in ("Fx","Fy","Fz","Mx","My","Mz")]
        for linear, key, tolerance in [(True,"unstagedLinearM",1e-6),(False,"unstagedNonlinearM",1e-4)]:
            q, _ = frame.solve(loads, steps=12, linear=linear)
            measured = norm(q[:,:3]).max()
            print("Matched wrench",key,"Python m",measured,"C# m",reference[key])
            assert abs(measured-reference[key]) < tolerance
    rows = study(u,8,8,[1,5,10,15])
    refined = study(u,16,16,[15])
    assert abs(refined[-1]["peak_mm"]-rows[-1]["peak_mm"]) < .1
    path.with_name("warren-nonlinear.json").write_text(json.dumps(
        dict(source=peak,results=rows,refined=refined),indent=2))
