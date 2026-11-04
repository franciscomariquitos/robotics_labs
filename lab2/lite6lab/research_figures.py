"""Matched fixed-camera evidence, all taken from saved actual simulation states."""
import json
import numpy as np
import matplotlib.pyplot as plt
from PIL import Image,ImageDraw
from .redesign_figures import RecordedRenderer,_font,FIGURES
from .experiments import FINAL,RESULTS,save_json
from .arm_swing import load_swing
from .trajectory import JointPlan
from .research import motion_metrics,BASELINE,OUT
from .kinematics import Kinematics

def match_camera(source,destination):
    for field in ('lookat','distance','azimuth','elevation'):
        setattr(destination.camera,field,getattr(source.camera,field))
    destination.camera_settings=dict(source.camera_settings)

def save_gif(frames,times,path):
    durations=np.maximum(10,np.rint(np.r_[np.diff(times),.05]*1000/10)*10).astype(int)
    frames[0].save(path,save_all=True,append_images=frames[1:],duration=durations.tolist(),
                   loop=0,optimize=False,disposal=2)
    return {'file':path.name,'frames':len(frames),'playback_duration_s':float(durations.sum()/1000),
            'simulated_duration_s':float(times[-1]),'speed_multiplier':1.}

def render_research(s,data,animation):
    FIGURES.mkdir(exist_ok=True,parents=True);(FINAL/'frames').mkdir(exist_ok=True)
    settings={};animations={};samples=s.phase_samples()
    old=load_swing(json.loads((BASELINE/'parameters.json').read_text()));od=np.load(BASELINE/'simulation.npz')
    for view in ('three_quarter','side'):
        renderer=RecordedRenderer(s,data,view=view);settings[view]=renderer.camera_settings
        montage=Image.new('RGB',(3*720,3*540),'white')
        for i,(t,label) in enumerate(samples):
            im=renderer.frame(t,label.upper());montage.paste(im,(i%3*720,i//3*540))
            if view=='three_quarter':im.save(FINAL/'frames'/f'research_{i+1:02d}_{label.lower().replace(" ","_")}.png')
        montage.save(FIGURES/'07_configurations.png' if view=='three_quarter' else FINAL/'frames'/'research_side_phases.png')
        if animation:
            times=np.r_[np.arange(0,s.duration-1e-10,.05),s.duration]
            frames=[renderer.frame(float(t)) for t in times]
            animations[view]=save_gif(frames,times,FINAL/f'swing_{view}.gif')
            del frames
            # Baseline rerendered in exactly the same camera and physical scale.
            previous=RecordedRenderer(old,od,view=view);match_camera(renderer,previous)
            ot=np.r_[np.arange(0,old.duration-1e-10,.05),old.duration]
            frames=[previous.frame(float(t),'PREVIOUS | '+str(round(t,2))+' s') for t in ot]
            animations['previous_'+view]=save_gif(frames,ot,FINAL/f'previous_matched_{view}.gif')
            previous.close();del frames
        renderer.close()
    return {'configurations':[{'t_s':float(t),'phase':label} for t,label in samples],
        'rendered_source':'Saved actual q and finger positions, linearly interpolated only at display timestamps.',
        'camera_settings':settings,'animations':animations,'attached_geometry':'unchanged stock narrow gripper',
        'physical_state_override':False,'path_overlay':'Reference TCP line, not attached geometry',
        'comparison':'Same camera, SI scale and 1x physical playback; durations intentionally differ.'}

def comparison_figures(s,plan,data):
    from .figures import save,COLORS
    old=load_swing(json.loads((BASELINE/'parameters.json').read_text()));z=np.load(BASELINE/'joint_plan.npz')
    op=JointPlan(z['t'],z['q']);od=np.load(BASELINE/'simulation.npz')
    ov=motion_metrics(old,op,od);nv=motion_metrics(s,plan,data)
    om=json.loads((BASELINE/'simulation_metrics.json').read_text());nm=json.loads((FINAL/'simulation_metrics.json').read_text())
    save_json(FINAL/'baseline_comparison.json',{'previous':{'name':old.name,**ov,'simulation':om},
        'redesigned':{'name':s.name,**nv,'simulation':nm},
        'scope':'Same base, ball, model, collision audit, 2 ms simulation controller, fixed matched cameras and real-time playback. Different reference and duration.'})
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    measures=['top_tcp_height_m','finish_tcp_height_m','top_distal_mean_height_m','finish_distal_mean_height_m']
    x=np.arange(4)
    for offset,v,label,c in [(-.18,ov,'Previous',COLORS[1]),(.18,nv,'Research redesign',COLORS[0])]:
        axes[0,0].bar(x+offset,[v[k] for k in measures],.36,label=label,color=c)
        axes[1,0].bar(np.arange(6)+offset,v['joint_excursion_deg'],.36,label=label,color=c)
    axes[0,0].set(xticks=x,xticklabels=['TCP top','TCP finish','Distal mean top','Distal mean finish'],ylabel='Base Z (m)',title='Whole-arm elevation');axes[0,0].legend()
    axes[1,0].set(xticks=np.arange(6),xticklabels=[f'J{i}' for i in range(1,7)],ylabel='Joint excursion (deg)',title='Individual joint participation')
    for dd,label,c in [(od,'Previous',COLORS[1]),(data,'Research redesign',COLORS[0])]:
        axes[0,1].plot(dd['t'],dd['tcp_speed'],label=label,color=c)
        axes[1,1].plot(dd['t'],1000*dd['clearance'],label=label,color=c)
    axes[0,1].set(xlabel='Time (s)',ylabel='TCP speed (m/s)',title='Unscaled physical time');axes[0,1].legend()
    axes[1,1].axhline(8,color='gray',ls='--',label='New 8 mm requirement');axes[1,1].axhline(5,color='red',ls=':',label='Original 5 mm gate')
    axes[1,1].set(xlabel='Time (s)',ylabel='Minimum surface gap (mm)',title='Same full-geometry collision policy');axes[1,1].legend()
    save(fig,'10_baseline_comparison.png')
    phases=[('Address',0.,0.),('Top',old.knots[2],s.knots[2]),('Passage',old.passage_time,s.passage_time),('Finish',old.duration,s.duration)]
    for view in ('three_quarter','side'):
        rn=RecordedRenderer(s,data,width=600,height=450,view=view);ro=RecordedRenderer(old,od,width=600,height=450,view=view);match_camera(rn,ro)
        panel=Image.new('RGB',(2400,900),'white')
        for i,(label,ot,nt) in enumerate(phases):
            panel.paste(ro.frame(ot,'PREVIOUS: '+label.upper()),(i*600,0));panel.paste(rn.frame(nt,'NEW: '+label.upper()),(i*600,450))
        panel.save(FIGURES/('11_visual_comparison.png' if view=='three_quarter' else '15_side_comparison.png'));rn.close();ro.close()
    kin=Kinematics('mjcf');fig,axes=plt.subplots(2,1,figsize=(11,7),layout='constrained')
    for dd,label,c in [(od,'Previous',COLORS[1]),(data,'Redesign',COLORS[0])]:
        tt=dd['t'][::10];st=[kin.state(q) for q in dd['q'][::10]]
        for idx,style in [(2,':'),(3,'--'),(5,'-')]:
            axes[0].plot(tt,[v.origins[idx,2] for v in st],color=c,ls=style,label=f'{label} link{idx+1}')
        axes[1].plot(tt,[v.tcp[2,3] for v in st],color=c,label=label)
    axes[0].set(ylabel='Base Z (m)',title='Link3 elbow, link4 forearm endpoint, link6 flange origin');axes[0].legend(ncol=3)
    axes[1].set(ylabel='TCP height (m)',xlabel='Time (s)',title='Actual TCP height; same origin/scale');axes[1].legend();save(fig,'13_link_elevation.png')
    rows=json.loads((OUT/'candidate_comparison.json').read_text());panel=Image.new('RGB',(720*len(rows),540*2),'white')
    for i,r in enumerate(rows):
        ss=load_swing(r['parameters']);dd=np.load(OUT/(ss.name+'_simulation.npz'));rr=RecordedRenderer(ss,dd)
        for j,(tt,label) in enumerate([(ss.knots[2],'TOP'),(ss.duration,'FINISH')]):
            panel.paste(rr.frame(tt,ss.name.upper()+' | '+label),(i*720,j*540))
        rr.close()
    panel.save(FIGURES/'14_candidate_poses.png')
    columns=[('TCP top (mm)','top_tcp_height_m',1000),('TCP finish (mm)','finish_tcp_height_m',1000),
             ('Distal mean at top (mm)','top_distal_mean_height_m',1000),('Top to finish span (mm)','top_to_finish_span_m',1000),
             ('TCP path length (m)','tcp_path_length_m',1),('Duration (s)','duration_s',1)]
    lines=['# Matched comparison','', '| Measure | Previous | Redesign |','| --- | ---: | ---: |']
    lines += [f'| {label} | {ov[key]*factor:.3f} | {nv[key]*factor:.3f} |' for label,key,factor in columns]
    for label,key,factor in [('Minimum gap (mm)','minimum_clearance_m',1000),('Peak TCP speed (m/s)','max_tcp_speed_m_s',1),('Peak joint speed (rad/s)','max_joint_speed_rad_s',1)]:
        lines.append(f'| {label} | {om[key]*factor:.4f} | {nm[key]*factor:.4f} |')
    lines+=['','All entries above use actual simulated states. Same model, ball, controller cadence and cameras.','',
            'The new reference is slower in absolute time because it traverses a much larger path under the same speed caps.',
            'The elbow origin is already near its geometric height ceiling in the baseline; distal arm elevation and elbow-joint travel are the substantial changes.']
    (FINAL/'comparison.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
