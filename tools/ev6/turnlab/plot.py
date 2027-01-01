if __package__:
    from . import scenarios
else:
    import scenarios
if __package__:
    from .compare import *
else:
    from compare import *
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
if Path(font).exists():
    plt.rcParams['font.family']=FontProperties(fname=font).get_name()
fig,axs=plt.subplots(2,2,figsize=(11,7),layout='constrained')
for col,key in enumerate(['left','right']):
    p=scenarios.profiles()[key]
    for mode,c,title in [(0,'#bc502a','原版角度控制'),(2,'#007876','第二版路徑回授')]:
        ref,path,e,h,a,u=simulate(p,mode)
        if mode==0:axs[0,col].plot(ref.imag,ref.real,'--',color='#33374a',label='模擬參考線',lw=3)
        axs[0,col].plot(path.imag,path.real,color=c,label=title)
        axs[1,col].plot(np.arange(len(e))*DT,np.sign(p[1].sum())*e.real*100,color=c)
    axs[0,col].set_title(['左轉情境','右轉情境'][col])
    axs[0,col].set_aspect('equal',adjustable='datalim')
    axs[0,col].set_xlabel('橫向位置 (m)')
    axs[1,col].set_xlabel('模擬時間 (s)')
    axs[1,col].axhline(0,c='gray',lw=.7)
    for ax in axs[:,col]:ax.grid(alpha=.2)
axs[0,0].set_ylabel('前進方向 (m)')
axs[1,0].set_ylabel('位置差 (cm)    負值向外 / 正值向內')
fig.legend(*axs[0,0].get_legend_handles_labels(),loc='outside upper center',ncol=3)
fig.savefig(ROOT/'comparison.png',dpi=155)
