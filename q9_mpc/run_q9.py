"""Independent nonlinear plant integration and intersample extrema checks."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1'); os.environ.setdefault('OMP_NUM_THREADS','1')
import argparse,json,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq
from model import *
from mpc import MPC

def simulate(N=20,duration=4.,margin=.001,Rscale=1.):
    ctrl=MPC(N,Rscale,margin); x=INITIAL.copy(); ts=[0.]; xs=[x.copy()]; us=[]; iterations=[]; extrema=[]; nodal=[x.copy()]; solve_times=[]
    for k in range(round(duration/DT)):
        start=time.perf_counter(); u,it=ctrl.control(x); solve_times.append(time.perf_counter()-start); us.append(u); iterations.append(it)
        t0=k*DT; t1=(k+1)*DT
        sol=solve_ivp(lambda t,y:rhs(y,u),(t0,t1),x,rtol=1e-10,atol=1e-12,max_step=.001,dense_output=True)
        if not sol.success: raise RuntimeError(sol.message)
        tt=np.linspace(t0,t1,51); yy=sol.sol(tt).T; ts.extend(tt[1:]); xs.extend(yy[1:]); x=sol.y[:,-1]; nodal.append(x.copy())
        def coord(t):
            e,p=points(sol.sol(t)[:2]); return np.r_[e,p][[0,2,1,3]]
        def speed(t):
            a,b,v,w=sol.sol(t); ex=-L*np.sin(a)*v; ey=L*np.cos(a)*v
            return np.array([ex,ex-L*np.sin(a+b)*(v+w),ey,ey+L*np.cos(a+b)*(v+w)])
        vv=np.array([speed(t) for t in tt]); candidates=[(t0,coord(t0)),(t1,coord(t1))]
        for j in range(4):
            for i in np.where(vv[:-1,j]*vv[1:,j]<0)[0]:
                root=brentq(lambda t:speed(t)[j],tt[i],tt[i+1],xtol=1e-13); candidates.append((root,coord(root)))
        extrema.extend(candidates)
        if k%20==0: print(f't={t0:.2f}, torque={u}, iterations={it}',flush=True)
    t=np.asarray(ts); X=np.asarray(xs); U=np.asarray(us); e,p=points(X[:,:2]); ex=np.array([v for _,v in extrema]); et=np.array([t for t,_ in extrema]); coords=np.c_[e[:,0],p[:,0],e[:,1],p[:,1]]; minima=np.minimum(coords.min(axis=0),ex.min(axis=0)); boundaries=np.array([WALL,WALL,FLOOR,FLOOR]); end=X[-1]; ne,nt=points(np.asarray(nodal)[:,:2]); node_min=np.c_[ne[:,0],nt[:,0],ne[:,1],nt[:,1]].min(axis=0)
    a,b,v,w=end; tip_speed=L*np.array([-np.sin(a)*v-np.sin(a+b)*(v+w),np.cos(a)*v+np.cos(a+b)*(v+w)])
    m={'N':N,'horizon_s':N*DT,'Q':ctrl.Q.tolist(),'R':ctrl.R.tolist(),'P':ctrl.P.tolist(),'constraint_buffer_m':margin,'duration_s':duration,'initial_torque_Nm':U[0].tolist(),'max_abs_torque_Nm':np.max(abs(U),axis=0).tolist(),'min_position_m':dict(zip(['elbow_x','tip_x','elbow_y','tip_y'],minima.tolist())),'min_node_position_m':node_min.tolist(),'min_clearance_m':(minima-boundaries).tolist(),'tip_x_min_time_s':float(et[np.argmin(ex[:,1])]),'final_tip_m':p[-1].tolist(),'terminal_position_error_m':float(np.linalg.norm(p[-1]-TARGET)),'terminal_joint_velocity_norm_rad_s':float(np.linalg.norm(end[2:])),'terminal_q_rad':end[:2].tolist(),'terminal_tip_speed_m_s':float(np.linalg.norm(tip_speed)),'max_ipopt_iterations':max(iterations),'median_solve_time_s':float(np.median(solve_times)),'max_solve_time_s':max(solve_times),'all_solves_succeeded':True,'constraints_satisfied_numerically':bool(np.all(minima>=boundaries) and np.all(abs(U)<=LIMIT+1e-12))}
    return SimpleNamespace(t=t,x=X,u=U,tc=np.arange(len(U))*DT,controller=ctrl,metrics=m)

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--N',type=int,default=20); ap.add_argument('--duration',type=float,default=4.); ap.add_argument('--margin',type=float,default=.001); ap.add_argument('--rscale',type=float,default=1.); ap.add_argument('--gui',action='store_true'); ap.add_argument('--show',action='store_true'); ap.add_argument('--speed',type=float,default=1.); ap.add_argument('--output',default='results'); args=ap.parse_args(); out=Path(args.output); out.mkdir(parents=True,exist_ok=True)
    run=simulate(args.N,args.duration,args.margin,args.rscale); print(json.dumps(run.metrics,indent=2)); (out/'metrics.json').write_text(json.dumps(run.metrics,indent=2)); e,p=points(run.x[:,:2]); np.savetxt(out/'trajectory.csv',np.c_[run.t,run.x,e,p],delimiter=',',header='t,q1,q2,dq1,dq2,elbow_x,elbow_y,tip_x,tip_y',comments=''); np.savetxt(out/'torques.csv',np.c_[run.tc,run.u],delimiter=',',header='t,tau1,tau2',comments=''); from plotting import plot_run; plot_run(run,out/'q9_mpc.png',args.show)
    if args.gui:
        from viewer import view
        view(run,args.speed)
if __name__=='__main__': main()
