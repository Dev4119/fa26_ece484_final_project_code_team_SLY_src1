"""Independently score recorded Highbay M4 telemetry; no ROS or actuator access."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
# The near straight branch of the installed Highbay Lane_Left/Right mesh
# has center-of-stripe crossings at -1.6404 and +1.6404 m (x=-38…-10).
HALF_LANE = 1.6404


def read_jsonl(file):
    if not file.exists():
        return []
    return [json.loads(l) for l in file.read_text().splitlines() if l]


def interval_summary(stamps, condition, max_dt=.15):
    segments = []
    active = None
    for i, flag in enumerate(condition):
        if active is not None and (not flag or stamps[i] - stamps[i-1] > max_dt):
            segments.append((active, i-1))
            active = None
        if flag and active is None:
            active = i
    if active is not None:
        segments.append((active, len(stamps)-1))
    return segments


def geometry(trial):
    measured = ROOT / "results/highbay_control/footprint.json"
    if measured.exists():
        hull = np.asarray(json.loads(measured.read_text())["hull"])
        method = "convex hull of nominal simulator collision meshes including wheels"
    else:
        hull = np.array([[-1.392002, -.895],[-1.392002,.895],[1.442002,-.895],[1.442002,.895]])
        method = "conservative bounding rectangle of nominal Highbay collision meshes"
    scene = ET.parse(trial/"highbay_m4.sdf").getroot()
    model = scene.find(".//model[@name='portable_stop_sign']")
    sign = None
    if model is not None:
        world = np.fromstring(model.findtext("pose"),sep=" ")
        face = np.fromstring(model.findtext(".//visual[@name='sign_face']/pose", default="0 0 0 0 0 0"),sep=" ")
        # Fixture is static and level; center of the front painted face in world XY.
        c, s = np.cos(world[5]), np.sin(world[5])
        sign = world[:2] + [c*face[0]-s*face[1],s*face[0]+c*face[1]]
    stripe = scene.find(".//model[@name='stop_line']/link/visual/geometry/box/size")
    half_stripe = float(stripe.text.split()[0])*.5 if stripe is not None else None
    return hull, method, sign, half_stripe


def matched_ranges(objects, poses, sign):
    if sign is None:
        return []
    by_time = {r.get("odom_stamp",r["stamp"]):r for r in poses}
    times = np.array(sorted(by_time))
    if len(times) < 2:
        return []
    xy = np.array([[by_time[t]["x"],by_time[t]["y"]] for t in times]).T
    yaw = np.unwrap([by_time[t]["yaw"] for t in times])
    scans = {}
    for ob in objects:
        if ob["name"]!="stop sign" or str(ob.get("valid","")).lower()!="true":
            continue
        scan_ns = ob.get("range_scan_stamp_ns")
        if scan_ns is None:
            # Simulated clouds have no per-point firing offsets. The logged
            # point age is precisely (scan header - image header) in ms.
            if ob.get("point_age_ms") is None:
                continue
            scan_ns = round((ob["t"] + float(ob["point_age_ms"])*.001)*1.e9)
        ts = int(scan_ns)*1.e-9
        if not times[0] <= ts <= times[-1]:
            continue
        i = np.searchsorted(times,ts).clip(1,len(times)-1)
        if times[i]-times[i-1]>.15:
            continue
        x,y = [np.interp(ts,times,axis) for axis in xy]
        phi = np.interp(ts,times,yaw)
        truth = float((sign[0]-x)*np.cos(phi)+(sign[1]-y)*np.sin(phi))
        entry = {"t":ts, "rgb_t":ob["t"], "range_m":float(ob["forward_m"]),
                 "truth_m":truth, "error_m":float(ob["forward_m"])-truth}
        if ts not in scans or abs(ob["t"]-ts)<abs(scans[ts]["rgb_t"]-ts):
            scans[ts] = entry
    return [scans[k] for k in sorted(scans)]



def stripe_audit(trial, rows):
    """In world XY, check selected boundary traces exactly where they pass the stop stripe."""
    trace = trial/"lane_trace.jsonl"
    if not rows or not trace.is_file():
        return None
    scene = ET.parse(trial/"highbay_m4.sdf").getroot()
    stripe = scene.find(".//model[@name='stop_line']")
    if stripe is None:
        return None
    pose = [float(v) for v in stripe.findtext("pose").split()]
    thickness,width,_ = [float(v) for v in stripe.findtext(".//geometry/box/size").split()]
    # Calibration of the same installed Highbay RGB camera. Original frame
    # geometry is 800x600, horizontal FOV 1.3962634, principal point (400,300).
    f = 400. / np.tan(1.3962634/2)
    cx,cy = 400.,300.
    z,cam_x = 1.636,.394
    poses = {r.get("odom_stamp",r["stamp"]):r for r in rows}
    ts = np.array(sorted(poses))
    xs,ys,phis = np.asarray([[poses[t][k] for t in ts] for k in ("x","y","yaw")])
    phis = np.unwrap(phis)
    selected_frames = visible_frames = crossing_frames = bad_frames = selected_at_bar = 0
    intersections = {"left":[],"right":[]}
    identities = set()
    examples = {}
    for line in trace.open():
        item=json.loads(line)
        t=item["stamp_ns"]*1e-9
        if not ts[0]<=t<=ts[-1]:
            continue
        x,y,phi = (np.interp(t,ts,v) for v in (xs,ys,phis))
        c,s = np.cos(phi),np.sin(phi)
        forward=(pose[0]-x)*c+(pose[1]-y)*s-cam_x
        if forward<=0 or cy+f*z/forward>=600:
            continue
        visible_frames+=1
        if not item.get("selected"):
            continue
        selected_frames+=1
        identities.add(tuple(item["selected"]))
        spans = bad = touches = False
        for side in ("left","right"):
            pix=np.asarray(item.get(side,[]))
            if len(pix)<2:
                continue
            pix=pix[pix[:,1]>cy]
            if len(pix)<2:
                continue
            xbase = cam_x + f*z/(pix[:,1]-cy)
            ybase = (cx-pix[:,0])*z/(pix[:,1]-cy)
            wx=x+c*xbase-s*ybase
            wy=y+s*xbase+c*ybase
            # Use all adjacent segments, not just a linear fit to two endpoints.
            for j in np.flatnonzero((wx[:-1]-pose[0])*(wx[1:]-pose[0]) <= 0):
                dx=wx[j+1]-wx[j]
                if abs(dx)<1e-8:
                    lateral=(wy[j]+wy[j+1])/2-pose[1]
                else:
                    lateral=wy[j]+(pose[0]-wx[j])/dx*(wy[j+1]-wy[j])-pose[1]
                spans=True
                intersections[side].append(float(lateral))
                if abs(lateral)<=width/2:
                    touches=True
                if abs(lateral)<width/2-.1 or (side=="left") != (lateral>0):
                    bad=True
            # Also catch an incorrectly selected nearly transverse segment whose
            # midpoint lies on the stripe surface without crossing its center.
            xm=(wx[1:]+wx[:-1])/2
            ym=(wy[1:]+wy[:-1])/2
            near=(np.abs(xm-pose[0])<=thickness/2+.04)&(np.abs(ym-pose[1])<width/2-.1)
            if np.any(near & (np.abs(np.diff(wy))>np.abs(np.diff(wx)))):
                bad=True
        crossing_frames+=int(spans)
        bad_frames+=int(bad)
        selected_at_bar+=int(touches)
        if spans:
            for target in (-28.,-24.,-21.):
                if target not in examples or abs(x-target)<examples[target][0]:
                    examples[target]=(abs(x-target),float(x),t,item["left"],item["right"])
    result=dict(in_camera_fov_frames=visible_frames,frames_with_boundary=selected_frames,
        frames_with_selected_side_spanning_stop_station=crossing_frames,
        frames_intersecting_painted_width=selected_at_bar,wrong_side_or_transverse_interior_frames=bad_frames,
        selected_ids=sorted(identities),stripe_half_width_m=width/2,
        intersection_lateral_m={side:[min(v),max(v)] if v else None for side,v in intersections.items()},
        method="world XY using nominal Highbay RGB intrinsics and mounting; line-center crossing, interior excludes 0.10 m at each tip",
        evidence="stripe_audit.jpg" if examples else None)
    if examples and (trial/"first_person.mp4").is_file():
        import cv2
        cap=cv2.VideoCapture(str(trial/"first_person.mp4"))
        fps=cap.get(cv2.CAP_PROP_FPS)
        pics=[]
        for _,x,t,left,right in examples.values():
            slot=round((t-rows[0]["stamp"])*fps)
            cap.set(cv2.CAP_PROP_POS_FRAMES,max(0,slot))
            ok,im=cap.read()
            if not ok:
                continue
            for p,color in ((left,(45,230,100)),(right,(255,190,40))):
                if p: cv2.polylines(im,[np.rint(p).astype(np.int32)],False,color,2,cv2.LINE_AA)
            im=im[240:,:]  # original coordinates above, crop only the presentation
            cv2.putText(im,f"trace {t:.2f} s | x {x:.2f} m",(10,im.shape[0]-12),
                        cv2.FONT_HERSHEY_SIMPLEX,.68,(255,255,255),2,cv2.LINE_AA)
            pics.append(cv2.resize(im,(560,252)))
        cap.release()
        if pics:
            cv2.imwrite(str(trial/"stripe_audit.jpg"),np.hstack(pics))
            result["view_alignment"]="nearest 8 Hz first-person video slot; geometry score uses timestamped trace and interpolated odometry"
    return result


def score(trial):
    rows = read_jsonl(trial/"telemetry.jsonl")
    objects = read_jsonl(trial/"objects.jsonl")
    events_path = trial/"transitions.json"
    events = json.loads(events_path.read_text()) if events_path.exists() else []
    specs = json.loads((trial/"scoring_geometry.json").read_text())
    hull, method, sign, half_stripe = geometry(trial)
    out = dict(samples=len(rows), objects=len(objects), footprint=method,
               state_transitions=[{"stamp":r["stamp"],"state":r["state"],"reason":r.get("reason","")} for r in events],
               detected_stop_boxes=sum(ob["name"]=="stop sign" for ob in objects))
    out["valid_face_observations"] = sum(ob["name"]=="stop sign" and str(ob.get("valid","")).lower()=="true" for ob in objects)
    fig,axes = plt.subplots(3,2,figsize=(11,8),layout="constrained")
    if rows:
        t = np.array([r["stamp"] for r in rows]); elapsed = t-t[0]
        def field(k): return np.asarray([float(r[k]) for r in rows])
        steer, v, x, y, yaw = [field(k) for k in ("steering","measured","x","y","yaw")]
        fw = np.cos(yaw[:,None])*hull[:,0]-np.sin(yaw[:,None])*hull[:,1]+x[:,None]
        side = np.sin(yaw[:,None])*hull[:,0]+np.cos(yaw[:,None])*hull[:,1]+y[:,None]-specs["lane_center_y"]
        over = np.maximum(0.,np.max(np.abs(side),axis=1)-HALF_LANE)
        segments = interval_summary(t, over > .001)
        out["lane_crossing"] = dict(max_outside_m=float(over.max()), total_observed_s=sum(float(t[b]-t[a]) for a,b in segments),
                                    events=len(segments), all_returned=bool(segments[-1][1]<len(t)-1) if segments else None,
                                    half_width_m=HALF_LANE,threshold_m=.001,
                                    reference="nominal underlying straight lane, including covered paint in the start area")
        out["travel_forward_m"] = float(x[-1]-specs["start_x"])
        handoff = next((i for i,r in enumerate(rows) if str(r["handoff"]).lower()=="true"),None)
        out["handoff"] = None if handoff is None else dict(distance_m=float(x[handoff]-specs["start_x"]),
                              before_steer_rad=float(steer[handoff-1]) if handoff else None,
                              at_steer_rad=float(steer[handoff]),
                              step_rad=float(steer[handoff]-steer[handoff-1]) if handoff else None)
        resumes = [i for i,r in enumerate(rows) if int(r["resume_count"])>0]
        out["resumed_forward_m"] = float(x[-1]-x[resumes[0]]) if resumes else None
        out["continued_three_m"] = bool(out["resumed_forward_m"]>=3.) if resumes else None
        clearance = specs["stop_line_x"] - fw.max(axis=1)
        hold = np.array([r["state"]=="STOP_HOLD" and abs(v[i])<.05 for i,r in enumerate(rows)])
        observed = interval_summary(t,hold)
        # Include actual low-speed odom samples at the RESUME transition to capture
        # the measured hold boundary, but never count any later movement as hold.
        still = (hold | np.array([r["state"]=="RESUME" and abs(v[i])<.05 for i,r in enumerate(rows)]))
        measurement_t = np.array([r.get("odom_stamp",r["stamp"]) for r in rows])
        support = interval_summary(measurement_t,still)
        out["hold"] = None if not observed else dict(clearance_min_m=float(min(clearance[hold])),
                  clearance_max_m=float(max(clearance[hold])), inside_window=bool(np.all((clearance[hold]>=.3)&(clearance[hold]<=.7))),
                  to_near_edge_min_m=float(min(clearance[hold])-half_stripe) if half_stripe is not None else None,
                  time_below_005_with_resume_sample_s=max(float(measurement_t[b]-measurement_t[a]) for a,b in support),
                  measured_min_abs_mps=float(np.min(np.abs(v[hold]))),
                  measured_max_abs_mps=float(np.max(np.abs(v[hold]))))
        matched = matched_ranges(objects,rows,sign)
        err = np.array([m["error_m"] for m in matched])
        out["face_error"] = dict(matched_scans=len(matched),
              timing="odom source stamps" if "odom_stamp" in rows[0] else "latest odometry labelled with adapter tick; approximate interpolation",
              forward_bias_m=float(err.mean()) if err.size else None,
              median_abs_m=float(np.median(np.abs(err))) if err.size else None,
              p95_abs_m=float(np.percentile(np.abs(err),95)) if err.size else None,
              max_abs_m=float(np.max(np.abs(err))) if err.size else None,
              first_face=matched[0] if matched else None)
        axes[0,0].plot(elapsed,v,label="Measured"); axes[0,0].plot(elapsed,field("speed"),"--",label="Request")
        axes[0,0].set_ylabel("Speed (m/s)"); axes[0,0].legend()
        axes[0,1].plot(elapsed,steer); axes[0,1].set_ylabel("Requested steering (rad)")
        if sign is not None:
            axes[1,0].plot(elapsed,clearance); axes[1,0].axhspan(.3,.7,color="seagreen",alpha=.18,label="Stop window")
            if hold.any(): axes[1,0].plot(elapsed[hold],clearance[hold],".",ms=2,label="Hold")
            axes[1,0].legend()
        else:
            axes[1,0].text(.5,.5,"No stop sign in this fixture",ha="center",transform=axes[1,0].transAxes)
        axes[1,0].set_ylabel("Bumper to stop line (m)")
        axes[1,1].plot(elapsed,over); axes[1,1].set_ylabel("Footprint outside lane (m)")
        if matched:
            st=np.array([m["t"]-t[0] for m in matched])
            axes[2,0].plot(st,[m["truth_m"] for m in matched],label="Scene")
            axes[2,0].scatter(st,[m["range_m"] for m in matched],s=3,label="LiDAR")
            axes[2,0].legend(); axes[2,1].plot(st,err)
        else:
            for ax in axes[2]:
                ax.text(.5,.5,"No time-matched sign-face observations",ha="center",transform=ax.transAxes)
        axes[2,0].set_ylabel("Sign ahead of vehicle (m)"); axes[2,1].set_ylabel("LiDAR minus scene (m)")
        palette={"LANE_TRACK":"#207862","STOP_APPROACH":"#b26700","STOP_HOLD":"#933899","RESUME":"#2063ac","STOPPED":"#a13030"}
        drawn = set()
        for e in events:
            color=palette.get(e["state"])
            if color:
                for ax in axes.flat:
                    ax.axvline(e["stamp"]-t[0],lw=.6,color=color,alpha=.45)
                if e["state"] not in drawn:
                    axes[0,1].plot([],[],color=color,lw=1,label=e["state"].replace("_"," ").title())
                    drawn.add(e["state"])
        if drawn: axes[0,1].legend(fontsize=7,loc="best")
        for ax in axes.flat:
            ax.grid(True,alpha=.2); ax.set_xlabel("Elapsed simulation time (s)")
    else:
        for ax in axes.flat: ax.axis("off")
        fig.text(.5,.5,"No active telemetry recorded",ha="center")
    out["transverse_stop_line"] = stripe_audit(trial,rows)
    fig.suptitle(f"{trial.name}   |   independent Highbay telemetry review")
    fig.savefig(trial/"independent_score.png",dpi=125)
    plt.close(fig)
    (trial/"independent_score.json").write_text(json.dumps(out,indent=2,allow_nan=False)+"\n")
    print(json.dumps(out,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("trial",type=Path)
    score(p.parse_args().trial)
