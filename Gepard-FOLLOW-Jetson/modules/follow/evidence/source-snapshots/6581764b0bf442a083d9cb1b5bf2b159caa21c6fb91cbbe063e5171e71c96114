#!/usr/bin/env python3
"""RTL, native approach, low visual centering and bounded final LAND.

Only this harness arms/takes off and selects RTL on its own SITL. The independent
companion, using real camera observations, owns RTL->LAND and loss->BRAKE.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import shutil
from pathlib import Path
import socket
import subprocess
import sys
import time
import tomllib
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from run_gazebo import PARAMS, free_port, prepare_model, stop_child, configure_wsl_renderer
from gazebo_fpv import prepare_camera_model, add_image_panel
from gazebo_landing import make_world, platform_speed, DECK_HEIGHT
from centered_landing_metrics import evaluate_centered_landing
from gepard_landing.bridge import load_config


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--speed', type=float, default=0, help='platform speed: 0 stationary or up to 1 m/s east')
    parser.add_argument('--height', type=float, default=30)
    parser.add_argument('--duration', type=float, default=180, help='maximum landing simulation seconds')
    parser.add_argument('--scenario', choices=('visible','late','lost','absent','terminal-loss'), default='visible')
    parser.add_argument('--reveal-at', type=float, default=20, help='late scenario: reveal camera at this RTL elapsed second')
    args = parser.parse_args(argv)
    if sys.platform != 'linux':
        parser.error('Run in the configured Ubuntu/WSL environment')
    if not all(math.isfinite(v) for v in (args.speed,args.height,args.duration,args.reveal_at)):
        parser.error('Arguments must be finite')
    if not 0 <= args.speed <= 1 or not 5 <= args.height <= 30 or not 10 <= args.duration <= 300 or args.reveal_at < 0:
        parser.error('speed 0..1, height 5..30, duration 10..300, nonnegative reveal-at')
    from pymavlink import mavutil
    session = uuid.uuid4().hex
    runtime = ROOT/'test-results'/(time.strftime('%Y%m%d_%H%M%S')+'_centered_'+args.scenario+'_'+session[:6])
    runtime.mkdir(parents=True)
    upstream = (ROOT/'.sitl/ardupilot_gazebo').resolve(strict=True)
    binary = (ROOT/'.sitl/arducopter').resolve(strict=True)
    used = set()
    p0,p1,p2 = (free_port(used) for _ in range(3))
    fdm,rc_port,sim_in,irlock,target_port,monitor_port = (free_port(used,socket.SOCK_DGRAM) for _ in range(6))
    prepare_model(upstream, runtime, fdm)
    camera = tomllib.loads((ROOT/'config/centered-landing-vision.toml').read_text())['camera']
    shutil.copyfile(ROOT/'config/centered-landing-vision.toml', runtime/'vision-config.toml')
    prepare_camera_model(upstream, runtime, width=camera['width'], height=camera['height'],
        horizontal_fov_rad=camera['horizontal_fov_rad'], pitch_down_rad=camera['pitch_down_rad'], update_rate_hz=30,
        offset_frd_m=tuple(camera['offset_frd_m']))
    world = make_world(ROOT/'simulation/gazebo/gepard_follow.sdf', runtime/'landing.sdf', board_visible=args.scenario!='absent')
    tree = ET.parse(world)
    add_image_panel(tree.getroot().find('world'), '/gepard/vision/image', 'Ladowanie ArUco | GPS +7 m | kamera AR0234')
    tree.write(world, encoding='utf-8', xml_declaration=True)
    config = (ROOT/'config/centered-landing.toml').read_text().replace('udpin:127.0.0.1:14600',f'tcp:127.0.0.1:{p1}')
    config = config.replace('bind_port = 14601',f'bind_port = {target_port}')
    # Children use runtime as cwd; a relative path also works in long checkouts.
    config = config.replace('log_dir = "logs/centered-landing"','log_dir = "logs"')
    (runtime/'landing.toml').write_text(config)
    load_config(runtime/'landing.toml')  # reject configuration before arming SITL
    expected = tomllib.loads(config)['expected_parameters']
    params = [line for line in PARAMS.splitlines() if not line.startswith('FOLL_')]
    iris_parameters = ROOT/'simulation/gazebo/centered-iris.parm'
    params += iris_parameters.read_text().splitlines()
    params += [f'{k} {v}' for k,v in expected.items()]
    # Copter-4.7.1 SIM_GPS1_GLTCH_X is in latitude DEGREES, despite its name.
    # A constant 7m north error exists before EKF initialisation. GPS2 is off.
    params += ['AHRS_EKF_TYPE 3', 'EK3_ENABLE 1',
               f'SIM_GPS1_GLTCH_X {math.degrees(7/6378137):.12g}', 'GPS2_TYPE 0',
               'LAND_SPD_HIGH_MS 1.5','LAND_ALT_LOW_M 5',
               'WP_SPD 3','WP_ACC 1.5','ATC_ANGLE_MAX 20', 'DISARM_DELAY 5',
               f'RTL_ALT_M {args.height}', 'RTL_ALT_FINAL_M 0', 'RTL_LOIT_TIME 1000']
    (runtime/'sitl-only.parm').write_text('\n'.join(params)+'\n')
    env = os.environ.copy()
    configure_wsl_renderer(env)
    env['GZ_PARTITION'] = 'gepard_landing_'+session
    env['GZ_IP'] = '127.0.0.1'
    env['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join([str(runtime/'models'), str(upstream/'models'), env.get('GZ_SIM_RESOURCE_PATH','')])
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join([str(upstream/'build'),env.get('GZ_SIM_SYSTEM_PLUGIN_PATH','')])
    os.environ['GZ_PARTITION'],os.environ['GZ_IP'] = env['GZ_PARTITION'],env['GZ_IP']
    report = {'passed':False,'scenario':args.scenario,'entry':'RTL','platform_speed_mps':args.speed,
        'gps_bias_north_m':7.,'height_m':args.height,'touchdown_tolerance_m':.2,
        'source':'RGB ArUco PnP -> camera-relative BODY_FRD -> LAND approach -> GUIDED centering -> final LAND',
        'physics':'Gazebo Harmonic; dynamic velocity-controlled collision deck, contact sensor',
        'vision_fault':{'reveal_at_s':args.reveal_at if args.scenario=='late' else None,
                        'drop_after_land_s':6 if args.scenario=='lost' else None,
                        'drop_after_guided_s':.5 if args.scenario=='terminal-loss' else None,
                        'drop_duration_s':8 if args.scenario in ('lost','terminal-loss') else 0},
        'expect_hold':args.scenario in ('lost','terminal-loss'),'result_dir':str(runtime),
        'binary_sha256':hashlib.sha256(binary.read_bytes()).hexdigest()}
    sources = list((ROOT/'gepard_landing').glob('*.py'))+[Path(__file__), ROOT/'tools/gazebo_landing.py',
        ROOT/'tools/run_landing_vision.py', ROOT/'tools/centered_landing_metrics.py',
        ROOT/'tools/landing_metrics.py', ROOT/'tools/rtl_landing_metrics.py',
        ROOT/'gepard_follow/mavlink_link.py',ROOT/'tools/gazebo_fpv.py',ROOT/'config/centered-landing-vision.toml',
        ROOT/'config/centered-landing.toml', iris_parameters]
    report['source_sha256'] = {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (runtime/'session.json').write_text(json.dumps(report,indent=2))
    print(f'Ladowanie: {runtime}',flush=True)
    children,handles = [],[]
    connection = monitor = None
    scene = None
    rows = []
    csv_stream = (runtime/'landing-trajectory.csv').open('w',newline='')
    writer = None

    def launch(name, command):
        handle = (runtime/(name+'.log')).open('w')
        handles.append(handle)
        child = subprocess.Popen(command, cwd=runtime, env=env,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(child)
        return child

    try:
        from gazebo_landing import create_scene
        scene = create_scene()
        server = launch('gazebo',['gz','sim','-r','-s','-v','3',str(world)])
        gui = None if args.headless else launch('gazebo-gui',['gz','sim','-g','-v','2'])
        simulator = launch('sitl',[str(binary),'--model','JSON','--home','50,19,200,0',
            '--serial0',f'tcp:{p0}','--serial1',f'tcp:{p1}','--serial2',f'tcp:{p2}',
            '--defaults',str(runtime/'sitl-only.parm'),'--sim-address','127.0.0.1',
            '--sim-port-out',str(fdm),'--sim-port-in',str(sim_in),'--rc-in-port',str(rc_port),
            '--irlock-port',str(irlock),'--speedup','1'])
        deadline=time.monotonic()+30
        while connection is None:
            if simulator.poll() is not None or server.poll() is not None:
                raise RuntimeError('SITL/Gazebo failed during startup')
            try:
                connection=mavutil.mavlink_connection(f'tcp:127.0.0.1:{p0}',source_system=255)
            except OSError:
                if time.monotonic()>deadline: raise RuntimeError('SITL endpoint not ready')
                time.sleep(.2)
        hb=connection.wait_heartbeat(timeout=30)
        if hb is None: raise RuntimeError('No SITL heartbeat')
        connection.mav.request_data_stream_send(1,1,0,20,1)
        connection.mav.command_long_send(1,1,512,0,148,0,0,0,0,0,0)
        monitor=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        monitor.bind(('127.0.0.1',monitor_port))
        monitor.setblocking(False)
        position=gps=None
        position_received=gps_received=0.
        heartbeat_received=time.monotonic()
        armed=bool(hb.base_mode&128)
        mode=hb.custom_mode
        ekf=0
        throttle=1000
        next_hb=next_drive=next_row=0.
        landing_start=None
        vision=bridge=None
        vision_status={}
        vision_received=0.
        last_print=0.

        def pump(seconds):
            nonlocal position,gps,position_received,gps_received,heartbeat_received,mode,armed,ekf
            nonlocal next_hb,next_drive,next_row,vision_status,vision_received,writer,last_print
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                now=time.monotonic()
                for child,name in ((server,'Gazebo'),(simulator,'SITL'),(vision,'vision'),(bridge,'bridge')):
                    if child is not None and child.poll() is not None:
                        raise RuntimeError(f'{name} exited: {child.returncode}; see session logs')
                if gui is not None and gui.poll() is not None:
                    raise RuntimeError(f'GUI closed ({gui.returncode})')
                if now>=next_hb:
                    connection.mav.heartbeat_send(6,8,0,0,0)
                    connection.mav.rc_channels_override_send(1,1,1500,1500,throttle,1500,0,0,0,0)
                    next_hb=now+1
                for _ in range(200):
                    msg=connection.recv_match(blocking=False)
                    if msg is None: break
                    if (msg.get_srcSystem(),msg.get_srcComponent()) != (1,1): continue
                    kind=msg.get_type()
                    if kind=='HEARTBEAT':
                        mode,armed=msg.custom_mode,bool(msg.base_mode&128)
                        heartbeat_received=now
                    elif kind=='GLOBAL_POSITION_INT':
                        position=msg
                        position_received=now
                    elif kind=='GPS_RAW_INT':
                        if gps is None or msg.time_usec != gps.time_usec:
                            gps_received=now
                        gps=msg
                    elif kind=='EKF_STATUS_REPORT': ekf=msg.flags
                    elif kind=='HOME_POSITION':
                        report['fc_home_ne_m']=[math.radians(msg.latitude/1e7-50)*6378137,
                            math.radians(msg.longitude/1e7-19)*6378137*math.cos(math.radians(50))]
                    elif kind=='AUTOPILOT_VERSION':
                        v=msg.flight_sw_version
                        report['firmware']=f'{v>>24}.{(v>>16)&255}.{(v>>8)&255}'
                    elif kind=='STATUSTEXT':
                        report.setdefault('fc_messages',[]).append(str(msg.text))
                        print(f'SITL: {msg.text}',flush=True)
                for _ in range(50):
                    try: payload,_=monitor.recvfrom(65535)
                    except BlockingIOError: break
                    vision_status=json.loads(payload)
                    vision_received=now
                sim_time,stats_received,_,drone=scene.snapshot()
                pad,contact,last_contact,contact_count=scene.landing_snapshot()
                drone,pad,drone_sim_s,pad_sim_s=scene.physical_snapshot()
                if drone_sim_s is not None and pad_sim_s is not None:
                    sim_time=max(sim_time or 0,drone_sim_s,pad_sim_s)
                # Transport callbacks may complete during telemetry processing.
                # Measure age AFTER snapshotting them, not at loop entry.
                now=time.monotonic()
                if scene.clock_error(): raise RuntimeError(scene.clock_error())
                elapsed=sim_time-landing_start if sim_time is not None and landing_start is not None else 0
                if now>=next_drive:
                    scene.drive(platform_speed(elapsed,args.speed))
                    next_drive=now+.05
                if landing_start is not None and position and drone and pad and now>=next_row:
                    if now-position_received>2 or now-heartbeat_received>3 or now-drone[0]>.5 or now-pad[0]>.5:
                        raise RuntimeError('Stale aircraft/platform telemetry')
                    gps_n=math.radians(gps.lat/1e7-50)*6378137 if gps else math.nan
                    gps_e=math.radians(gps.lon/1e7-19)*6378137*math.cos(math.radians(50)) if gps else math.nan
                    row=dict(t=elapsed,mode=mode,armed=armed,drone_n=drone[1],drone_e=drone[2],drone_z=drone[3],
                        drone_t=drone_sim_s-landing_start,pad_t=pad_sim_s-landing_start,
                        pad_n=pad[1],pad_e=pad[2],pad_z=pad[3],height_over_deck_m=drone[3]-pad[3]-DECK_HEIGHT,
                        error_m=math.hypot(drone[1]-pad[1],drone[2]-pad[2]),
                        fc_alt_m=position.relative_alt/1000,fc_speed_mps=math.hypot(position.vx,position.vy)/100,
                        gps_n=gps_n,gps_e=gps_e,gps_error_n_m=gps_n-drone[1],gps_error_e_m=gps_e-drone[2],
                        gps_age_s=now-gps_received,
                        fc_n=math.radians(position.lat/1e7-50)*6378137,
                        fc_e=math.radians(position.lon/1e7-19)*6378137*math.cos(math.radians(50)),
                        platform_command_mps=platform_speed(elapsed,args.speed),
                        vision_status=vision_status.get('status',''),marker_id=vision_status.get('marker_id',''),
                        image_masked=vision_status.get('image_masked',False),
                        vision_down_m=vision_status.get('down_m',''),vision_age_s=now-vision_received,
                        contact_count=contact_count,drone_pose_age_s=now-drone[0],pad_pose_age_s=now-pad[0])
                    if writer is None:
                        writer=csv.DictWriter(csv_stream,fieldnames=list(row)); writer.writeheader()
                    writer.writerow(row)
                    csv_stream.flush()
                    rows.append(row)
                    if mode == 4 and 'first_guided_confirmed_time_s' not in report:
                        report['first_guided_confirmed_time_s'] = elapsed
                        confirmed = runtime/'guided-confirmed.json'
                        temporary = runtime/'guided-confirmed.tmp'
                        temporary.write_text(json.dumps({'sim_time_s': landing_start+elapsed}))
                        temporary.replace(confirmed)
                    if mode == 9 and 'first_land_confirmed_time_s' not in report:
                        report['first_land_confirmed_time_s'] = elapsed
                        # Test fault timing only: this does not supply a target
                        # or aircraft pose to the detector or controller.
                        confirmed = runtime/'landing-confirmed.json'
                        temporary = runtime/'landing-confirmed.tmp'
                        temporary.write_text(json.dumps({'sim_time_s': landing_start+elapsed}))
                        temporary.replace(confirmed)
                    next_row=now+.05
                    if now-last_print>=5:
                        print(f'{elapsed:5.1f}s mode={mode} | wysokosc {row["drone_z"]:.2f}m | blad XY {row["error_m"]:.3f}m | {row["vision_status"]}',flush=True)
                        last_print=now
                    if mode not in (6,9,4,17): raise RuntimeError(f'Unexpected mode {mode} during RTL trial')
                time.sleep(.005)

        required=mavutil.mavlink.EKF_ATTITUDE|mavutil.mavlink.EKF_VELOCITY_HORIZ|mavutil.mavlink.EKF_POS_HORIZ_ABS
        ready_since=None
        for _ in range(120):
            pump(1)
            ready=(position and gps and ekf&required==required and scene.landing_snapshot()[0]
                   and scene.snapshot()[3] and any('is using GPS' in m for m in report.get('fc_messages',[])))
            ready_since=(ready_since or time.monotonic()) if ready else None
            if ready_since and time.monotonic()-ready_since>=10: break
        else: raise RuntimeError('EKF/GPS/physics not ready')
        connection.mav.set_mode_send(1,1,4)
        pump(2)
        if mode!=4: raise RuntimeError('SITL refused GUIDED')
        for _ in range(90):
            connection.mav.command_long_send(1,1,400,0,1,0,0,0,0,0,0)
            pump(.5)
            if armed: break
        if not armed: raise RuntimeError('SITL refused arming')
        connection.mav.command_long_send(1,1,512,0,242,0,0,0,0,0,0)
        connection.mav.command_long_send(1,1,22,0,0,0,0,0,0,0,args.height)
        for _ in range(65):
            pump(1)
            if position.relative_alt/1000>args.height-.5: break
        else: raise RuntimeError('Takeoff altitude not reached')
        throttle=1500
        # Leave HOME by 30m first. Navigation uses the FC/GPS estimate only.
        # The marker is at true N7; the stable biased HOME is true N0 / GPS N7.
        nominal_lat=round((50+math.degrees(-23/6378137))*1e7)
        connection.mav.set_position_target_global_int_send(0,1,1,6,3576,
            nominal_lat,190000000,args.height,0,0,0,0,0,0,0,0)
        for _ in range(45):
            pump(1)
            if abs(position.lat-nominal_lat)/1e7*111319.5<1 and abs(position.vx)<30:
                break
        else: raise RuntimeError('Departure waypoint not reached before RTL')
        pump(2)
        report['departure_physical_position_ne']=list(scene.snapshot()[3][1:3])
        vision=launch('vision',[sys.executable,str(ROOT/'tools/run_landing_vision.py'),'--output',str(runtime),
            '--target-port',str(target_port),'--monitor-port',str(monitor_port),'--session',session,
            '--wait-for-start', '--reveal-at',str(args.reveal_at if args.scenario=='late' else -1),
            '--drop-after-land',str(6 if args.scenario=='lost' else -1),
            '--drop-after-guided',str(.5 if args.scenario=='terminal-loss' else -1),
            '--drop-duration',str(8 if args.scenario in ('lost','terminal-loss') else 0)])
        bridge=launch('bridge',[sys.executable,str(ROOT/'landing_main.py'),'--config',str(runtime/'landing.toml')])
        # The bridge must be alive without a target; do not wait for acquisition.
        pump(3)
        scene.reset_contacts()
        connection.mav.set_mode_send(1,1,6)
        for _ in range(20):
            pump(.1)
            if mode==6: break
        else: raise RuntimeError('SITL did not confirm RTL')
        landing_start=scene.snapshot()[0]
        (runtime/'landing-start.json').write_text(json.dumps({'sim_time_s':landing_start}))
        print(f'RTL: scenario={args.scenario}; single ID0, nadir camera, GPS +7m',flush=True)
        wall_start=time.monotonic()
        camera_helper=None
        hold_started=None
        while scene.snapshot()[0]-landing_start<args.duration:
            pump(.1)
            if gui is not None and camera_helper is None:
                camera_helper=launch('camera',[sys.executable,str(ROOT/'tools/gazebo_camera.py'),
                    '--output',str(runtime),'--target','iris'])
            if not armed:
                pump(2)
                report['autodisarmed']=True
                break
            if mode==17:
                hold_started=hold_started if hold_started is not None else scene.snapshot()[0]
                # Keep recording beyond deliberate camera reappearance. A
                # detected code must not automatically release the latched HOLD.
                if scene.snapshot()[0]-hold_started>=15:
                    break
            if time.monotonic()-wall_start>args.duration*4+60:
                raise RuntimeError('Landing simulation wall-clock timeout')
        pad,contact,last_contact,contact_count=scene.landing_snapshot()
        # Contact callbacks may be newer than the final recorded pose row.
        # Select evidence at/before the CSV boundary, never widen its age gate.
        last_contact=scene.last_contact_before(landing_start+rows[-1]['t']) if rows else None
        report['contacts']=contact_count
        report['last_contact_evaluated_sim_s']=last_contact
        report['raw_contact_sample']=scene.raw_contact_sample
        report['first_contact']=contact
        ground_contact,ground_count=scene.ground_snapshot()
        report['first_ground_contact']=ground_contact
        report['ground_contacts']=ground_count
        if rows:
            report['final_error_m']=rows[-1]['error_m']
            report['min_height_over_deck_m']=min(r['height_over_deck_m'] for r in rows)
            report['mean_gps_bias_north_m']=sum(r['gps_error_n_m'] for r in rows)/len(rows)
            report['final_armed']=armed
            report['duration_s']=rows[-1]['t']
        for child in (vision,bridge):
            stop_child(child)
            children.remove(child)
        vision=bridge=None
        with (runtime/'landing-vision.csv').open(newline='') as stream:
            vision_rows=list(csv.DictReader(stream))
        bridge_events=[]
        for path in (runtime/'logs').glob('landing_*.jsonl'):
            bridge_events.extend(json.loads(line) for line in path.read_text().splitlines())
        report.update(evaluate_centered_landing(rows, scenario=args.scenario, vision_rows=vision_rows,
            bridge_events=bridge_events, ground_contact=ground_contact, deck_contact=contact,
            last_contact_sim_s=last_contact, platform_speed_mps=args.speed,
            autodisarmed=report.get('autodisarmed',False), final_armed=armed, start_sim_s=landing_start))
    except Exception as exc:
        report['error']=str(exc)
        print(f'Blad: {exc}',flush=True)
    except KeyboardInterrupt:
        report['error']='Stopped by user'
    finally:
        for child in reversed(children):
            try: stop_child(child)
            except Exception as exc: report.setdefault('cleanup_errors',[]).append(str(exc))
        if connection: connection.close()
        if monitor: monitor.close()
        for h in handles: h.close()
        csv_stream.close()
        if 'error' in report or 'cleanup_errors' in report: report['passed']=False
        (runtime/'result.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2),flush=True)
    return 0 if report['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
