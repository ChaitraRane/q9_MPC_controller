"""Four-panel assignment figure and separate intersample clearance diagnostic."""
import numpy as np
import matplotlib.pyplot as plt
from model import *
from robot_visual import snapshot_panel

def plot_run(run,path,show=False):
    t,x=run.t,run.x; e,p=points(x[:,:2]); m=run.metrics
    fig,axs=plt.subplots(2,2,figsize=(12,7),layout='constrained')
    ax=axs[0,0]
    for i in range(2):
        line,=ax.plot(t,x[:,i],label=rf'$q_{i+1}$'); ax.axhline(run.controller.qref[i],color=line.get_color(),ls=':',lw=.8)
    ax.set(xlabel='Time (s)',ylabel='Angle (rad)',title='(a) Joint angles (dotted: target)'); ax.legend(loc='lower right')
    ax=axs[0,1]; tc=np.r_[run.tc,t[-1]]; u=np.vstack([run.u,run.u[-1]])
    for i in range(2):
        line,=ax.step(tc,u[:,i],where='post',label=rf'$\tau_{i+1}$');
        for s in [-1,1]: ax.axhline(s*LIMIT[i],ls=':',color=line.get_color(),lw=.9)
    ax.set(xlabel='Time (s)',ylabel='Torque (Nm)',title='(b) Applied torques (dotted: limits)'); ax.legend(loc='upper right')
    ax=axs[1,0]; ax.plot(t,e[:,0],label='Elbow'); ax.plot(t,p[:,0],label='Tip'); ax.axhline(WALL,color='k',ls='--',label='Wall'); tm=m['tip_x_min_time_s']; xm=m['min_position_m']['tip_x']; ax.plot(tm,xm,'ko',ms=3); ax.annotate(f'Min. clearance\n{1000*(xm-WALL):.3f} mm',(tm,xm),xytext=(.8,-.14),arrowprops={'arrowstyle':'->','lw':.8},fontsize=9)
    ax.set(xlabel='Time (s)',ylabel='Horizontal position (m)',title='(c) Wall clearance'); ax.legend(loc='upper right')
    snapshot_panel(fig,axs[1,1],t,x,[0,.15,tm,.75,t[-1]])
    for ax in [axs[0,0],axs[0,1],axs[1,0]]: ax.grid(alpha=.17)
    fig.suptitle(f'Q9 — Nonlinear MPC: N={m["N"]}, horizon={m["horizon_s"]:.2f} s',fontsize=14,fontweight='bold'); fig.savefig(path,dpi=240,bbox_inches='tight')
    if show: plt.show()
    plt.close(fig)
    fig,ax=plt.subplots(figsize=(7,3.5),layout='constrained'); ax.plot(t,1000*(p[:,0]-WALL),label='Tip clearance (1 ms samples)'); ax.plot(t[::50],1000*(p[::50,0]-WALL),'o',ms=4,label='Control instants (50 ms)'); ax.axhline(0,ls='--',color='k',label='Wall'); ax.axhline(1000*m['constraint_buffer_m'],ls=':',color='0.4',label='Prediction buffer'); ax.plot(tm,1000*(xm-WALL),'x',ms=7,label='Refined minimum'); ax.set(xlim=(.2,.9),ylim=(-.5,20),xlabel='Time (s)',ylabel='Wall clearance (mm)',title='Intersample clearance near wall'); ax.legend(fontsize=8); ax.grid(alpha=.2); fig.savefig(path.with_name('intersample.png'),dpi=220); plt.close(fig)
