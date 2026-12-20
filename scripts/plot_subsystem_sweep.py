from pathlib import Path
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
s=pd.read_csv('results/subsystem-sweep-v1/summary.csv').set_index('variant')
c=pd.read_csv('results/subsystem-sweep-v1/coverage_summary.csv').query("class_group=='vehicle'").set_index('model')
names=['baseline','long_lookahead','ego_combined','velocity_half','state_half','combined','lane']
labels=['Current directional baseline','Long-lookahead package','Halved ego errors + faster steering','Half object velocity error','Half all object-state errors','Combined ego + object changes','Lane-following restriction']
colors=['#385b75','#557c97','#557c97','#c77b32','#c77b32','#c77b32','#b54146']
fig,(ax,bx)=plt.subplots(1,2,figsize=(12,5.3),gridspec_kw={'width_ratios':[1.35,1]},layout='constrained')
y=list(range(len(names)))
ax.barh(y,[s.loc[n,'median_s'] for n in names],color=colors)
ax.set_yticks(y,labels);ax.invert_yaxis();ax.set_xlim(0,1.12)
for i,n in enumerate(names):ax.text(s.loc[n,'median_s']+.02,i,f"{s.loc[n,'median_s']:.2f} s",va='center',fontsize=10)
ax.set_xlabel('Median horizon (seconds)');ax.set_title('Median improves when assumptions change',loc='left',fontsize=12)
models={'baseline':'candidate','ego_combined':'candidate','velocity_half':'velocity_half','state_half':'state_half','combined':'state_half','lane':'lane'}
short={'baseline':'Baseline','ego_combined':'Ego changes','velocity_half':'Velocity error / 2','state_half':'State errors / 2','combined':'Combined','lane':'Lane restriction'}
for n,m in models.items():
 x=s.loc[n,'median_s'];rate=c.loc[m,'complete_failure_rate']*100
 bx.scatter(x,rate,s=65,color=colors[names.index(n)])
 offset={'baseline':(5,8),'ego_combined':(-10,-17),'velocity_half':(-65,-16),
         'state_half':(-40,14),'combined':(5,8),'lane':(5,8)}[n]
 bx.annotate(short[n],(x,rate),xytext=offset,textcoords='offset points',fontsize=9)
bx.set_yscale('log');bx.set_xlim(.54,1.04);bx.set_ylim(.06,20)
bx.set_xlabel('Median horizon (seconds)');bx.set_ylabel('Failed complete vehicle windows (%)')
bx.set_title('Longer horizons can lose coverage',loc='left',fontsize=12)
bx.grid(alpha=.2,which='both')
fig.suptitle('Subsystem tuning — 1,005 development plans',fontsize=16,fontweight='bold')
fig.supxlabel('42,888 complete two-second vehicle windows; correlated samples. Changes remain unvalidated assumptions.',fontsize=9)
for a in (ax,bx):a.spines[['top','right']].set_visible(False)
fig.savefig('docs/validation/evidence/subsystem_tuning_v1.png',dpi=180)
