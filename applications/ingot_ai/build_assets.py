"""Evidence figures for the PPT owner; no synthetic image presented as an Isaac screenshot."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from sensor import observe,rotation,PINS,LENGTH,WIDTH

ROOT=Path(__file__).resolve().parent/'results'

def main():
    plt.rcParams['svg.fonttype']='none'
    fig,ax=plt.subplots(figsize=(14,5));ax.set(xlim=(0,14),ylim=(0,5));ax.axis('off')
    blocks=[(.2,2.2,2.5,1.4,'TACTILE INPUT','Left 25 + Right 25 depths\nCalibrated jaw gap'),
            (3.5,2.2,2.6,1.4,'ANGLE REGRESSOR','80 learned trees\nNumPy inference'),
            (6.9,2.2,2.7,1.4,'ANGLE + INTERVAL','In-plane rotation\nTwo out-of-plane tilts'),
            (10.4,2.2,3.3,1.4,'OBSERVABILITY CHECK','Estimate or abstain\nNo automatic robot command')]
    for x,y,w,h,title,body in blocks:
        ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.04',facecolor='#e9f1f7',edgecolor='#287b8e'))
        ax.text(x+w/2,y+h-.35,title,ha='center',fontsize=11,weight='bold',color='#164352')
        ax.text(x+w/2,y+.5,body,ha='center',va='center',fontsize=11)
    for a,b in [(2.8,3.4),(6.2,6.8),(9.7,10.3)]:ax.annotate('',xy=(b,2.9),xytext=(a,2.9),arrowprops=dict(arrowstyle='->',lw=2,color='#287b8e'))
    ax.text(7,4.5,'Known-plate tactile angle estimation | 210 x 297 x 1 mm',ha='center',fontsize=18,weight='bold')
    ax.text(7,1.35,'TRAINING: geometry + randomized poses + sensor noise → synthetic pin depths → held-out evaluation',ha='center',fontsize=12)
    ax.text(7,.65,'EXISTING TA SYSTEM: M1013 / gripper / Furnace remain unchanged; AI observes a calibrated input stream.',ha='center',fontsize=11,color='#6a4d20')
    fig.tight_layout();fig.savefig(ROOT/'ai_schematic.png',dpi=180);fig.savefig(ROOT/'ai_schematic.svg');plt.close(fig)
    fig,axs=plt.subplots(2,4,figsize=(13,7))
    for col,psi in enumerate([-60,-30,0,45]):
        angles=[psi,3,-2];r=rotation(angles)
        corners=np.array([[0,-WIDTH/2,0],[0,WIDTH/2,0],[0,WIDTH/2,LENGTH],[0,-WIDTH/2,LENGTH],[0,-WIDTH/2,0]])@r.T
        axs[0,col].plot(corners[:,1],corners[:,2],color='#d47b15',lw=2)
        axs[0,col].scatter(PINS[:,0],PINS[:,1],s=9,color='#287b8e')
        axs[0,col].set(aspect='equal',xlim=(-340,340),ylim=(-100,360),title=f'In-plane {psi} deg',xlabel='y mm',ylabel='z mm')
        d=observe(angles,[[0,0]],18.)[0]
        im=axs[1,col].imshow(np.vstack([d[:25].reshape(5,5),np.full((1,5),np.nan),d[25:].reshape(5,5)]),origin='lower',vmin=0,vmax=8,cmap='viridis')
        fig.colorbar(im,ax=axs[1,col],fraction=.045,pad=.03,label='mm')
        axs[1,col].set(title='L / R depth maps (mm)',xticks=[],yticks=[])
    fig.suptitle('Synthetic contact examples — pin array sees a local edge, not the whole plate',fontsize=15)
    fig.tight_layout();fig.savefig(ROOT/'contact_angle_examples.png',dpi=170);plt.close(fig)
    metrics=json.loads((ROOT/'metrics.json').read_text())
    rows=[]
    for key,label in [('held_out','Held-out'),('noise_shift','Noise shift')]:
        m=metrics['tests'][key]
        rows.append([label,str(m['samples']),*[f'{v:.2f}°' for v in m['mae_deg']],f'{m["acceptance_rate"]*100:.1f}%'])
    fig,ax=plt.subplots(figsize=(12,3));ax.axis('off')
    table=ax.table(cellText=rows,colLabels=['Synthetic test','N','In-plane MAE','Tilt beta MAE','Tilt gamma MAE','Estimate rate'],loc='center',cellLoc='center')
    table.auto_set_font_size(False);table.set_fontsize(12);table.scale(1,2)
    for (row,col),cell in table.get_celld().items():
        if row==0:cell.set_facecolor('#164352');cell.set_text_props(color='white',weight='bold')
        else:cell.set_facecolor('#edf4f7')
    ax.set_title('All-frame error and abstention must be read together',fontsize=17,pad=15)
    fig.text(.5,.05,'Known near-end grasp; simulated sensor only. No real-gripper accuracy or splash claim.',ha='center',fontsize=11)
    fig.tight_layout();fig.savefig(ROOT/'metrics_table.png',dpi=180);fig.savefig(ROOT/'metrics_table.svg');plt.close(fig)
    for path in ROOT.glob('*.svg'):
        path.write_text('\n'.join(line.rstrip() for line in path.read_text().splitlines()).rstrip()+'\n')

if __name__=='__main__':main()
