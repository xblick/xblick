"""``xblick`` command line: look at what is published, measure a stream, save a frame, publish a test pattern.

    xblick router                                 # the Zenoh router every PC needs, instead of zenohd (router.py)
    xblick list                                   # the streams found within 2 s (--traffic: every topic)
    xblick list --connect 192.0.2.10 --zenoh-mode client  # ... of another PC, from a PC without a router
    xblick hz test/camera/color --connect …  # frame rate, latency from capture, dropped frames (or clouds)
    xblick snapshot test/camera/color out.png --connect …
    xblick test-camera                            # a moving test pattern as test/camera/color
    xblick cam /dev/video0                        # a live camera FFmpeg opens as cam/video0/color (needs xblick[cam])
    xblick cam                                    # ... camera and mode chosen in a list of this PC's cameras
    xblick rerun --connect …                      # every stream and node result in the Rerun viewer
    xblick view test/camera/color                 # a stream in a browser or VLC, served as MJPEG (view.py)
    xblick diagnostics test --connect …          # how the cameras' publishers are doing (<camera>/diagnostics)
    xblick mps --pipe-dir /tmp/xblick-mps         # NVIDIA MPS for the nodes on this PC's GPU (mps.py)
    xblick record --dir ~/recordings --connect …  # everything into MCAP files until stopped (recording.py)
    xblick recorder stop                          # tell the record and play node: record, stop, status, ...
    xblick play ~/recordings/recorder_*.mcap      # the same node, playing a recording onto its topics
    xblick recorder play recorder_2026-11-02T08-22-13.531839Z.mcap --loop  # ... or told to over Zenoh
    xblick recorder record --key 'sim/*' --key robot/joint_states --blocking --log-time header --file ep.mcap
    xblick play episode.mcap --pace step          # in lockstep: xblick recorder step [--frames N]
    xblick param --nodes                          # the nodes with parameters (parameters.py)
    xblick param --node test/camera --get  # their values; --describe, --set NAME:=VALUE [--atomically]
    xblick relay --stream test/camera/color      # xblick-relay with these arguments (needs xblick[relay])
    xblick clean                                  # the rings in /dev/shm, which a killed publisher left (clean.py)
    xblick                                             # without a command: the terminal interface (tui.py)
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from . import cam, clean, diagnostics, mps, poses, recording, rerun_bridge, ros, router, survey, topics, view
from . import session as zsession
from ._signals import SCRIPTS, held, interface_command, relay_command
from .camera import (CameraPublisher, ImageSubscriber, ProtocolError, StaticTransformPublisher, find_streams,
                     wait_for_info)
from .node import Terminated, end_on_signals
from .paths import expand_path
from .points import PointCloudSubscriber


def _list(args) -> int:
    if not args.traffic:
        return _list_streams(args)
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        meter = survey.TrafficMeter(z, survey.prefix_exprs(topics.domain_of(z), args.prefix or ""))
        time.sleep(args.seconds)
        meter.close()
        traffic = meter.snapshot()
        why = zsession.why_nothing(z)
    if not traffic:
        print(f"nothing received within {args.seconds:g} s" + (f"; {why}" if why else ""), file=sys.stderr)
        return 1
    for key in sorted(traffic):
        t = traffic[key]
        print(f"{key:60s} {t.count / args.seconds:6.1f} Hz  {t.bytes / max(t.count, 1) / 1e3:9.1f} kB  {t.encoding}")
    return 0


def _list_streams(args) -> int:
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        graph = z.ros.graph if z.ros is not None else None  # made first: it fills while the streams are looked for
        found = find_streams(z, args.prefix, args.seconds)
        ros_found = ros.camera_topics(graph, args.prefix) if graph is not None else []
        why = zsession.why_nothing(z)
    if not found and not ros_found:
        print(f"no stream answered within {args.seconds:g} s" + (f"; {why}" if why else ""), file=sys.stderr)
        return 1
    for base, r in found:
        if r.get("kind") == "image":
            what = r.get("encoding", "?") + (" labels" if r.get("labels") else "")
        elif r.get("kind") == "detections":
            what = r.get("type", "?").rpartition("/")[2]
        else:
            what = ",".join(r.get("fields", ["?"]))
        print(f"{base:45s} {what:8s} {','.join(r.get('transports', [])):26s} "
              f"source {r.get('source', '')!r:8s} host {str(r.get('host'))[:8]}  xblick {r.get('xblick')}"
              + (f"  relayed on {', '.join(h[:8] for h in r['relayed_by'])}" if r.get("relayed_by") else ""))
    for topic, kinds, nodes in ros_found:
        print(f"{topic:45s} {kinds:8s} {'ros':26s} node {', '.join(nodes)}")
    return 0


def ros_camera_topics(z, prefix: str = "") -> list[tuple[str, str, list[str]]]:
    """``ros.camera_topics`` of the session's ROS graph (Ros.graph; it knows ROS's publishers some time after it was
    made, a session's first call finds none): the ROS copies of the streams our programs publish are left out, they
    are the streams listed already."""
    return ros.camera_topics(z.ros.graph, prefix)


def _is_cloud(z, base: str) -> bool:
    """True if the stream's publisher says it is a point cloud stream, or a ROS topic's publishers send
    sensor_msgs/PointCloud2: a ROS name's, or for a stream of ours that no publisher of ours answers its ROS form
    ``/<base>/cloud`` (as auto reads it). A stream that does not answer is taken as images; its subscriber refuses it
    later if it is not."""
    if ros.is_topic(base):
        return z.ros is not None and _ros_types(z, base) == {ros.CLOUD_TYPE}
    records = wait_for_info(z, base)
    if records or z.ros is None:
        return any(r.get("kind") == "points" for r in records)
    try:
        cloud = ros.topic_of(topics.cloud(base))
    except ros.RosError:
        return False
    return ros.CLOUD_TYPE in _ros_types(z, cloud, 1.0)


def _ros_types(z, topic: str, timeout: float = 2.0) -> set[str]:
    """The types the ROS publishers of ``topic`` send, asked until one answers or ``timeout`` passed (a session just
    opened knows none yet)."""
    end = time.monotonic() + timeout
    while True:
        found = {t.type_name for t in ros.publishers(z, min(0.5, max(end - time.monotonic(), 0.05)), topic)}
        if found or time.monotonic() >= end:
            return found
        time.sleep(0.1)


def _hz(args) -> int:
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        if _is_cloud(z, args.stream):
            subscriber = PointCloudSubscriber(z, args.stream, transport=args.transport)
        else:
            subscriber = ImageSubscriber(z, args.stream, transport=args.transport)
        reported = None
        end = time.monotonic() + args.seconds if args.seconds else None
        window_start, frames, ages, sends = time.monotonic(), 0, [], []
        last_seq = None
        missing = 0
        while end is None or time.monotonic() < end:
            frame = subscriber.latest(timeout=1.0)
            now = time.monotonic()
            if frame is not None:
                frames += 1
                ages.append((frame.receive_ns - frame.stamp_ns) / 1e9)
                if frame.age_at_send_ns is not None:
                    sends.append(frame.age_at_send_ns / 1e9)
                if last_seq is not None and frame.seq is not None:
                    missing += max(frame.seq - last_seq - 1, 0)
                last_seq = frame.seq
            if subscriber.transport != reported:
                reported = subscriber.transport
                print(f"transport: {reported}")
            if now - window_start >= 1.0:
                if frames:
                    shape = "" if frame is None else getattr(frame, "image", getattr(frame, "points", None)).shape
                    send = (f"at send p50 {np.median(sends) * 1e3:6.1f} ms max {np.max(sends) * 1e3:6.1f} ms"
                            if sends else "at send -")
                    print(f"{frames / (now - window_start):5.1f} Hz  age at receive p50 {np.median(ages) * 1e3:7.1f} ms  "
                          f"max {np.max(ages) * 1e3:7.1f} ms  {send}  {shape}  skipped since start (seq gaps) "
                          f"{missing}")
                else:
                    print("no frames")
                window_start, frames, ages, sends = now, 0, [], []
        subscriber.close()
    return 0


def _snapshot(args) -> int:
    from PIL import Image as PILImage

    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        subscriber = ImageSubscriber(z, args.stream, transport=args.transport)
        frame = subscriber.latest(timeout=args.timeout)
        subscriber.close()
    if frame is None:
        print(f"no frame on {args.stream} within {args.timeout:g} s", file=sys.stderr)
        return 1
    image = frame.image
    if frame.encoding in ("bgr8", "bgra8"):
        image = image[..., [2, 1, 0]]
    elif frame.encoding in ("rgba8",):
        image = image[..., :3]
    elif image.dtype != np.uint8:
        print(f"{frame.encoding} is saved as 16-bit PNG without scaling", file=sys.stderr)
        image = image.astype(np.uint16)
    PILImage.fromarray(np.ascontiguousarray(image)).save(args.output)
    print(f"{args.output}: {frame.encoding} {frame.image.shape}, seq {frame.seq}, source {frame.source!r}, "
          f"frame {frame.header.frame_id!r}, age {frame.age_s * 1e3:.1f} ms")
    return 0


def test_pattern(width: int, height: int, t: float) -> np.ndarray:
    """Colour bars with a white bar moving across them (motion and latency are visible)."""
    x = np.arange(width)
    bars = np.array([[255, 255, 255], [255, 255, 0], [0, 255, 255], [0, 255, 0], [255, 0, 255], [255, 0, 0],
                     [0, 0, 255], [0, 0, 0]], np.uint8)
    row = bars[(x * len(bars)) // width]
    image = np.repeat(row[None], height, axis=0)
    position = int((t * 0.25 % 1.0) * width)
    image[:, max(position - 4, 0):position + 4] = 255
    return image


def _say_if_alone(z, prog: str):
    """A publisher's hint at its start when its session reached no router and no other session: then nobody receives
    its stream (a first-time user without zenohd). Only a hint: the program goes on as it is."""
    alone = zsession.alone(z)
    if alone:
        print(f"{prog}: nobody can receive this stream yet: {alone}", flush=True)


def add_cuda_device(parser):
    """``--cuda-device``: image streams also in a CUDA ring (``xblick play``, ``cam``, ``test-camera``)."""
    parser.add_argument("--cuda-device", type=int, default=None, metavar="ORDINAL",
                        help="image streams also in a CUDA ring on this device, as a camera with a GPU offers them "
                             "(default: shared memory only)")


def cuda_device_checked(args, prog: str) -> str | None:
    """The UUID of ``--cuda-device``'s GPU (None without the option); a GPU that cannot be used ends the command
    with one line and exit code 1, before anything starts."""
    if args.cuda_device is None:
        return None
    from .gpu import usable_device

    try:
        return usable_device(args.cuda_device)
    except RuntimeError as error:
        raise SystemExit(f"{prog}: --cuda-device {args.cuda_device}: {error}") from None


TEST_CAMERA_VFOV = 60.0  # degrees: the pinhole of xblick test-camera without a calibration or a field of view


def _test_camera(args) -> int:
    from .gpu import rings_text

    base = topics.stream_base(args.namespace, args.camera, args.stream)
    uuid = cuda_device_checked(args, "xblick test-camera")
    from .video import VideoError, camera_info_for

    w, h = args.size
    # the frame id names the body frame with --pose, the images are in its optical frame; by default the base, / as _
    body = args.frame_id or base.replace("/", "_")
    frame_id = body if args.pose is None else body + poses.OPTICAL_SUFFIX
    try:
        info, said = camera_info_for(w, h, frame_id, args.camera_info, args.hfov, args.vfov,
                                     assumed=("vertical", TEST_CAMERA_VFOV))
    except (VideoError, OSError) as error:
        raise SystemExit(f"xblick test-camera: {error}") from None
    camera = base.rpartition('/')[0]
    with zsession.open_from_args(args, prog=f"xblick {args.command}", camera=camera) as z:
        _say_if_alone(z, "xblick test-camera")
        publisher = tf_static = None
        try:
            publisher = CameraPublisher(z, base, encoding="rgb8", frame_id=frame_id, camera_info=info,
                                        source="test", cuda_device=args.cuda_device)
            if args.pose is not None:
                tf_static = StaticTransformPublisher(z, camera, poses.fixed_camera_transforms(
                    body, poses.pose_from(*args.pose), time.time_ns()))
                print(f"xblick test-camera: pose on {topics.tf_static(camera)}: {topics.WORLD} -> {body} "
                      f"({' '.join(f'{v:g}' for v in args.pose)}) -> {frame_id}, the images' frame", flush=True)
            print(f"xblick test-camera: {w}x{h} rgb8 at {args.fps:g} Hz (Ctrl-C to stop); {said}", flush=True)
            print(f"xblick test-camera: {rings_text(uuid, args.cuda_device)}", flush=True)
            print(f"xblick test-camera: publishing the stream {base}", flush=True)
            print(f"xblick test-camera: start a node with --camera {camera} (the camera, not the stream)", flush=True)
            period, start = 1.0 / args.fps, time.monotonic()
            while True:
                now = time.monotonic()
                publisher.publish(test_pattern(w, h, now - start))
                time.sleep(max(period - (time.monotonic() - now), 0.0))
        finally:
            for part in (publisher, tf_static):
                if part is not None:
                    part.close()


def _cam(args, parser) -> int:
    """``xblick cam``: a live camera as a stream (cam.py), its options the parameters of the node <camera>."""
    from .parameters import ParameterError, Parameters
    from .video import VideoError, camera_of

    try:
        cam.import_av()  # at once, before the session
        if args.stream is not None:
            camera_of(args.stream)  # checked before a camera is chosen
        if args.source is None:
            _choose_camera(args, parser)
        camera = cam.camera_for(args.source, cam.input_format(args.source, args.format), args.stream)
        namespace, _, name = camera.rpartition("/")
    except (ImportError, VideoError, cam.CamError) as error:
        raise SystemExit(f"xblick cam: {error}") from None
    cuda_device_checked(args, "xblick cam")
    with zsession.open_from_args(args, prog=f"xblick {args.command}", camera=camera) as z:
        _say_if_alone(z, "xblick cam")
        params = Parameters(z, name, namespace)
        try:
            params.configure(args)
            params.declare_options(parser, args)
            params.check_overrides()
            camera = cam.LiveCamera(z, args.source, args.stream, fmt=args.format, size=args.size, fps=args.fps,
                                    pixel_format=args.pixel_format, camera_info=args.camera_info, hfov=args.hfov,
                                    vfov=args.vfov, frame_id=args.frame_id, timeout=args.timeout,
                                    reconnect=args.reconnect, options=cam.parse_options(args.option),
                                    mjpeg=args.mjpeg, cuda_device=args.cuda_device, pose=args.pose)
            camera.run()
        except (cam.CamError, VideoError, ParameterError, cam.ffopts.OptionError) as error:
            raise SystemExit(f"xblick cam: {error}") from None
        except KeyboardInterrupt:
            pass
        finally:
            params.close()
    return 0


def _choose_camera(args, parser):
    """``xblick cam`` without a source: the camera and its mode chosen in the list (cam.select_source), written into
    ``args``; prints the command that starts the same without the list."""
    given = [option for option, value in (("--format", args.format), ("--pixel-format", args.pixel_format),
                                          ("--size", args.size), ("--fps", args.fps)) if value is not None]
    if given:
        raise cam.CamError(f"{', '.join(given)} without a source: the list chooses the mode; give the source as well, "
                           "or leave them out")
    prog = parser.prog.split()  # ["xblick", "cam"]
    rest = GIVEN[1:]  # the options given; no source, as there is none
    selected = cam.select_source(lambda chosen: [*prog, *chosen.arguments(), *rest])
    choice = selected.choice
    args.source = selected.source
    if choice.format is not None:
        args.pixel_format = choice.format.name
    if choice.size is not None:
        args.size = (choice.size.width, choice.size.height)
    if choice.rate is not None:
        args.fps = float(cam.v4l2.rate_text(choice.rate))  # as --fps reads the printed value
    print(f"{parser.prog}: starting {selected.source} with {choice.text()}; the same without the list:", flush=True)
    print(shlex.join([*prog, *selected.arguments(), *rest]), flush=True)


def _diagnostics(args) -> int:
    key = (args.prefix.strip("/") + "/**/" if args.prefix else "**/") + topics.DIAGNOSTICS
    lines = []
    errors = []

    def on_sample(sample):
        try:
            camera, array = diagnostics.read(sample)
        except Exception as error:  # noqa: BLE001 - shown in the main thread
            errors.append(error)
            return
        clock = time.strftime("%H:%M:%S", time.localtime(array.header.stamp.to_ns() / 1e9))
        for status in array.status:
            line = f"{clock}  {camera:28s} {status.name:16s} {diagnostics.level_name(status.level):5s} {status.message}"
            if args.values:
                line += "".join(f"\n    {kv.key}: {kv.value}" for kv in status.values)
            lines.append(line)

    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        subscriber = z.declare_subscriber(key, on_sample)
        start = time.monotonic()
        try:
            while not args.seconds or time.monotonic() - start < args.seconds:
                time.sleep(0.2)
                while lines:
                    print(lines.pop(0), flush=True)
                if errors:
                    raise errors[0]
        except KeyboardInterrupt:
            pass
        finally:
            subscriber.undeclare()
    return 0


def _bridged(found: list[tuple[str, dict]]) -> dict[str, list[str]]:
    """What find_streams found, as RerunBridge's arguments: label images (a segmenter's instances) are drawn over their
    camera's images, not as streams of their own; image streams without a compressed form (float disparity, feature
    maps), which the bridge reads, are left out."""
    def of(kind, labels=False):
        return [base for base, r in found if r.get("kind") == kind and bool(r.get("labels")) == labels
                and (kind != "image" or "compressed" in r.get("transports", ("compressed",)))]

    return {"bases": of("image"), "clouds": of("points"), "detections": of("detections"),
            "segmentations": of("image", labels=True)}


def _with_ros(found: dict[str, list[str]], graph, prefix: str) -> dict[str, list[str]]:
    """``found`` (``_bridged``) and the cameras that exist only as ROS topics (ros.camera_streams of ``graph``, the
    session's ROS graph; None: a session not in ROS 2), their image topics as streams and their PointCloud2 topics as
    point cloud streams."""
    if graph is None:
        return found
    ros_found = ros.camera_streams(graph, prefix)
    return dict(found, bases=found["bases"] + ros_found["images"], clouds=found["clouds"] + ros_found["clouds"])


def _marked(keys) -> str:
    """Keys for a line, a ROS topic's marked as ROS."""
    return ", ".join(f"{k} (ROS)" if ros.is_topic(k) else k for k in keys)


def _rerun_selection(args) -> dict[str, list[str]]:
    """What ``xblick rerun``'s command line names, as RerunBridge's selection (empty lists: nothing named)."""
    return {"bases": list(args.streams or []), "clouds": list(args.points or []),
            "detections": list(args.detections or []), "segmentations": list(args.segmentation or []),
            "trajectories": list(args.trajectory or []), "bodies": list(args.bodies or []),
            "imu": list(args.imu or []), "diagnostics": list(args.diagnostics or [])}


def _rerun(args, parser) -> int:
    from .parameters import ParameterError, Parameters

    rr = rerun_bridge.import_rerun()
    named = _rerun_selection(args)
    discover = not any(named.values())  # nothing named: everything found, looked for again every --report
    if discover and args.no_transforms:
        raise SystemExit("xblick rerun: --no-transforms is for a selection; without one it shows everything found")
    try:
        for kind, keys in named.items():
            for key in keys:
                rerun_bridge.check_entry(kind, key)
    except ValueError as error:
        raise SystemExit(f"xblick rerun: {error}") from None
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        graph = z.ros.graph if discover and z.ros is not None else None  # made first: it fills meanwhile
        if discover:
            found = _with_ros(_bridged(find_streams(z, args.prefix, args.seconds)), graph, args.prefix)
            if not found["bases"] + found["clouds"]:
                why = zsession.why_nothing(z)
                print(f"no stream answered within {args.seconds:g} s" + (f"; {why}" if why else ""), file=sys.stderr)
                return 1
        else:
            found = {kind: keys for kind, keys in named.items()}
        found["bases"] = [b for b in found["bases"] if b not in found["segmentations"]]
        rr.init("xblick", strict=True)
        if args.connect_viewer:
            rr.connect_grpc(args.connect_viewer)
        elif args.save:
            rr.save(args.save)
        elif args.serve is not None:
            url = rr.serve_grpc(grpc_port=args.serve)
            print(f"viewers connect with: rerun --connect {url}", flush=True)
            if args.web is not None:
                rr.serve_web_viewer(web_port=args.web, open_browser=False, connect_to=url)
                print(f"web viewer on port {args.web}", flush=True)
        else:
            rr.spawn(executable_path=rerun_bridge.viewer_executable())
        try:
            bridge = rerun_bridge.RerunBridge(z, rr, cloud_rate=args.cloud_rate, stale_after=args.stale_after,
                                              ages=not args.no_ages, no_transforms=args.no_transforms or [],
                                              camera_extras=discover, layout_after=args.layout_after,
                                              drop_unshown=discover, **found)
        except ValueError as error:
            raise SystemExit(f"xblick rerun: {error}") from None
        params = Parameters(z, args.name, "xblick")
        try:
            rerun_bridge.declare_selection(params, bridge, live=not discover,
                                           said=lambda line: print(f"xblick rerun: {line}", flush=True))
            params.declare_options(parser, args)
            params.check_overrides()
        except ParameterError as error:
            bridge.close()
            params.close()
            raise SystemExit(f"xblick rerun: {error}") from None
        selection = bridge.selection()
        print(f"bridging {_marked(k for kind in rerun_bridge.KINDS for k in selection[kind])} to Rerun "
              "(Ctrl-C to stop)", flush=True)
        if bridge.cameras:
            print(f"with the transforms (tf_static, tf) of {', '.join(bridge.cameras)}"
                  + ("" if discover else ": --no-transforms CAMERA leaves them out"), flush=True)
        print(f"selection: parameters of {params.key}, " + ("changeable while it runs (xblick param --node "
              f"{params.key} --set ...)" if not discover else "fixed: started without one, it shows everything found"),
              flush=True)
        said_layout = False
        try:
            while True:
                if discover:  # a node started later; the lookup takes the frame-rate line's time
                    started = time.monotonic()
                    looked = _with_ros(_bridged(find_streams(z, args.prefix, min(args.seconds, args.report))),
                                       graph, args.prefix)
                    added = bridge.add(**looked)
                    bridge.mark_ended(looked)  # the ages table's rows of publishers that are gone (#17)
                    if added:
                        print(f"bridging {_marked(added)} as well", flush=True)
                    time.sleep(max(0.0, args.report - (time.monotonic() - started)))
                else:
                    time.sleep(args.report)
                bridge.check()
                for _, why in bridge.unshown():  # a ROS camera found by discovery, of an encoding not shown
                    print(f"xblick rerun: {why}: left out", flush=True)
                params.refresh()  # the selection and where results are drawn, changed by themselves
                if bridge.layout_sent and not said_layout:
                    said_layout = True
                    print("layout sent to the viewer, once: what is added later appears in its data, not in the "
                          "layout", flush=True)
                streams = bridge.bases + bridge.clouds
                keys = streams + sorted(k for k in bridge.frames if k not in streams)  # + bodies, imu, diagnostics
                print("  ".join(f"{k} {bridge.frames[k] / args.report:.1f} Hz" for k in keys), flush=True)
                bridge.frames.clear()
        except KeyboardInterrupt:
            pass
        finally:
            params.close()
            bridge.close()
            # what Rerun still buffers goes to the viewer or the file (--save) before the process ends
            rr.disconnect()
    return 0


def _record(args) -> int:
    recording.import_mcap()  # at once, not at the first record command
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        recorder = recording.Recorder(z, expand_path(args.dir), name=args.name, namespace=args.namespace,
                                      prefix=args.prefix, points=args.points, split=args.split_minutes * 60.0,
                                      compression=args.compression)
        try:
            print(f"xblick record: ready, control on {recording.control_key(args.name, z.ros.domain)}", flush=True)
            if not args.paused:
                recorder.record(keys=args.key, blocking=args.blocking, log_time=args.log_time, file=args.file)
            while True:
                time.sleep(args.report)
                recorder.check()
                _report(recorder.status(), "xblick record")
        except KeyboardInterrupt:
            pass
        finally:
            recorder.close()  # the file is complete
            recorder.check()
    return 0


def _report(s: dict, prog: str):
    """The record and play node's status line; ``prog`` the command that started it."""
    if s["state"] == "recording":
        print(f"{prog}: recording {s['file']}, {s['messages']} messages, {s['bytes'] / 1e6:.1f} MB, "
              f"{s['topics']} topics, {s['dropped']} dropped", flush=True)
    elif s["play"] is not None:
        print(f"{prog}: {s['state']} {recording.position_text(s['play'])}, {s['play']['sent']} messages", flush=True)
    else:
        print(f"{prog}: idle", flush=True)


def _recorder(args) -> int:
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        if args.command_ == "status":
            result = recording.query_status(z, args.name)
        else:
            options = {}
            if args.command_ == "play":
                options = {"files": args.files, "rate": args.rate, "loop": args.loop, "prefix": args.prefix,
                           "keys": args.key or [], "cuda_device": args.cuda_device, "pace": args.pace,
                           "clock": args.clock, **({"commands": True} if args.commands else {}),
                           **_video_options(args, here=False)}
            elif args.command_ == "record":
                options = {k: v for k, v in (("keys", args.key), ("blocking", args.blocking or None),
                                             ("log_time", args.log_time), ("file", args.file)) if v is not None}
            elif args.command_ == "step":
                options = {k: v for k, v in (("frames", args.frames), ("until_ns", args.until_ns), ("key", args.key))
                           if v is not None}
            try:
                result = recording.request(z, args.name, args.command_, **options)
            except recording.RecordingError as error:
                print(json.dumps(error.result, indent=1))
                raise SystemExit(f"xblick recorder: {error}") from None
    print(json.dumps(result, indent=1))
    return 0


def _confirm_commands(files, keys, prefix: str = "") -> bool:
    """Whether ``xblick play`` plays the recordings' command channels (spec 15.1.2: every channel that is not camera
    or sensor data, recording.is_command_channel): those that ``--key`` does not ask for already are listed once and
    asked about on the terminal, ``play them too? [y/N]``. Without a terminal on stdin nothing is asked: False (the
    player leaves them out with one line)."""
    try:
        channels = recording.command_channels(files, keys, prefix)
    except (ValueError, FileNotFoundError) as error:
        raise SystemExit(f"xblick play: {error}") from None
    if not channels or not sys.stdin.isatty():
        return False
    print("xblick play: these channels are not camera or sensor data and can move a robot:", flush=True)
    for channel in channels:
        print(f"  {channel}", flush=True)
    try:
        answer = input("play them too? [y/N] ")
    except EOFError:
        answer = ""
    return answer.strip().lower() in ("y", "yes")


def _play(args) -> int:
    # absolute: the files on the command line are relative to the working directory, while Recorder.play takes a
    # relative file as relative to the node's directory (files given over Zenoh)
    files = [expand_path(f).absolute() for f in args.files]
    directory = expand_path(args.dir) if args.dir else files[0].resolve().parent
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        commands = args.commands or _confirm_commands(files, args.key or [], args.prefix)
        # the answer binds this process: a play request over its control key plays command channels only when
        # this program was started with --commands or the answer was yes (spec 15.1.2)
        recorder = recording.Recorder(z, directory, name=args.name, prog="xblick play", remote_commands=commands)
        try:
            try:
                player = recorder.play(files, rate=args.rate, loop=args.loop, prefix=args.prefix,
                                       keys=args.key or [], cuda_device=args.cuda_device, pace=args.pace,
                                       clock=args.clock, commands=commands, **_video_options(args))
            except (ValueError, FileNotFoundError, ImportError) as error:
                raise SystemExit(f"xblick play: {error}") from None
            print(f"xblick play: {len(player.topics)} topics" + (f" below {args.prefix}" if args.prefix else "")
                  + f", control on {recording.control_key(args.name, z.ros.domain)}", flush=True)
            while True:
                ended = recorder.wait_played(args.report)
                recorder.check()
                if ended:
                    if args.exit and recorder.state == "idle":
                        break
                    time.sleep(args.report)  # nothing playing: the next report then
                _report(recorder.status(), "xblick play")
        except KeyboardInterrupt:
            pass
        finally:
            recorder.close()
            recorder.check()
    return 0


def _add_video_arguments(p):
    """xblick play's (and xblick recorder play's) options for videos and image sequences (video.py). One rule for all
    (video.SHARED, video.PER_VIDEO): an option of a video is given once per video, in the order of the files, or once
    for all videos (not the names and poses), or not at all; another count ends the command with one line."""
    v = p.add_argument_group(
        "videos", "files that are not MCAP (a video FFmpeg reads, an image directory or glob; needs xblick[video]): "
                  "played at once, one stream each, on one clock. Each option below is given once per video, in the "
                  "order of the files, or once for all videos (not --stream, --camera, --frame-id, --pose: once per "
                  "video), or not at all; another count is refused")
    v.add_argument("--stream", action="append", metavar="BASE",
                   help="the stream base of a video, e.g. cam/rc_visard/left (once per video)")
    v.add_argument("--camera", action="append", default=None,
                   help="instead of --stream: the video's stream is <camera>/color (once per video)")
    v.add_argument("--offset-ms", action="append", type=float, metavar="MS",
                   help="a video's stamps and send times moved by this much (default 0)")
    v.add_argument("--camera-info", action="append", metavar="FILE",
                   help="a video's ROS calibration file (camera_calibration's YAML), of the size it plays at; every "
                        "field published as the file has it")
    v.add_argument("--frame-id", action="append", metavar="ID",
                   help="a video's frame id (once per video; default: the base, / as _); with --pose the body frame's")
    v.add_argument("--pose", action="append", type=float, nargs=6, default=None,
                   metavar=("X", "Y", "Z", "YAW", "PITCH", "ROLL"),
                   help="a video's fixed pose in the room, as xblick cam --pose: its body frame in world (metres, "
                        "degrees), published once on <camera>/tf_static and answered to later subscribers, the images "
                        "then in <frame id>_optical (once per video; default: no pose)")
    v.add_argument("--size", action="append", default=None, metavar="WxH", help="the frames scaled to this size")
    v.add_argument("--scale", action="append", type=float, default=None, help="the frames scaled by this factor")
    v.add_argument("--start", type=float, default=None, metavar="S", help="from this second of the videos (for all)")
    v.add_argument("--end", type=float, default=None, metavar="S", help="up to this second of the videos (for all)")
    v.add_argument("--fps", action="append", type=float, default=None,
                   help="the frames' times from this rate, not the file's (image sequences: needed)")
    v.add_argument("--hfov", action="append", type=float, default=None, metavar="DEG",
                   help="without --camera-info: a pinhole of this horizontal field of view (with none of --camera-info, "
                        "--hfov, --vfov: an assumed horizontal field of view of 60 degrees, said in the start line)")
    v.add_argument("--vfov", action="append", type=float, default=None, metavar="DEG",
                   help="... or of this vertical one")


def _video_options(args, here: bool = True) -> dict:
    """The video options given (none: an empty dict, which an MCAP playback takes). ``here``: calibration files
    relative to the working directory (xblick play), else to the node's directory (xblick recorder play)."""
    from .video import parse_size

    if args.camera and args.stream:
        raise SystemExit("xblick play: --camera or --stream, not both")
    streams = [f"{c}/color" for c in args.camera] if args.camera else args.stream
    infos = args.camera_info
    if infos and here:
        infos = [str(expand_path(f).absolute()) for f in infos]
    try:
        sizes = [parse_size(s) for s in args.size] if args.size else None
    except ValueError as error:
        raise SystemExit(f"xblick play: --size: {error}") from None
    options = {"streams": streams, "offsets_ms": args.offset_ms, "camera_infos": infos, "frame_ids": args.frame_id,
               "poses": args.pose, "size": sizes, "scale": args.scale, "start": args.start, "end": args.end,
               "fps": args.fps, "hfov": args.hfov, "vfov": args.vfov}
    return {k: v for k, v in options.items() if v is not None}


def _param(args) -> int:
    from . import parameters
    from .msg import ParameterType

    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        if args.nodes:
            found = parameters.find_nodes(z, args.timeout)
            if not found:
                print(f"no node offers parameters within {args.timeout:g} s", file=sys.stderr)
                return 1
            print("\n".join(found))
            return 0
        if not args.node:
            raise SystemExit("xblick param: --node <namespace>/<name> (or --nodes)")
        client = parameters.ParameterClient(z, args.node, args.timeout)
        if args.set:
            names = [s.partition(":=")[0] for s in args.set]
            if any(":=" not in s for s in args.set):
                raise SystemExit("xblick param: --set NAME:=VALUE")
            described = client.describe(names)
            descriptors = dict(zip(names, described))
            values = {}
            for item in args.set:
                name, _, given = item.partition(":=")
                if name not in descriptors or len(described) != len(names) \
                        or descriptors[name].type == ParameterType.NOT_SET:
                    raise SystemExit(f"xblick param: {args.node} has no parameter {name}")
                values[name] = parameters.from_text(descriptors[name], given)
            results = ([client.set_atomically(values)] if args.atomically else client.set(values))
            failed = False
            for name, r in zip(["(atomically)"] if args.atomically else names, results):
                print(f"{name}: {'set' if r.successful else 'refused: ' + r.reason}")
                failed = failed or not r.successful
            return 1 if failed else 0
        names = args.names or client.list()
        if args.dump:
            values = {n: v.value() for n, v in zip(names, client.get(names))}
            Path(args.dump).write_text(parameters.dump_params_file({client.name: values}))
            print(f"{len(values)} parameters of {client.name} in {args.dump}")
            return 0
        descriptors = client.describe(names) if args.describe else None
        for i, (name, value) in enumerate(zip(names, client.get(names))):
            line = f"{name} = {parameters.text(value.value())}"
            if descriptors is not None:
                d = descriptors[i]
                ranges = d.floating_point_range or d.integer_range
                extra = [ParameterType.NAMES[d.type]]
                if ranges:
                    r = ranges[0]
                    extra.append(f"{r.from_value:g} to {r.to_value:g}" + (f" step {r.step:g}" if r.step else ""))
                if d.additional_constraints:
                    extra.append(d.additional_constraints)
                if d.read_only:
                    extra.append("read-only")
                line += f"  ({'; '.join(extra)})" + (f"  {d.description}" if d.description else "")
            print(line)
    return 0


def _call_arguments(q):
    """The options of xblick service call and xblick action send_goal."""
    q.add_argument("--node", default=None, metavar="NAMESPACE/NAME",
                   help="the node that serves it (default: the longest key of a node with parameters that the key "
                        "lies below)")
    q.add_argument("--types", action="append", default=[], metavar="MODULE",
                   help="a Python module to import for its message types (repeat); modules in the entry point group "
                        "xblick.msgs are imported as well")
    q.add_argument("--timeout", type=float, default=2.0, help="s for finding the node and for each call")
    zsession.add_arguments(q)


def _type_of(lookup, name: str, modules: list[str]):
    """``lookup(name)`` after the given modules were imported; the entry point group's modules only when that fails."""
    from . import msg

    try:
        for module in modules:
            importlib.import_module(module)
        try:
            return lookup(name)
        except KeyError:
            msg.load_types()
    except ImportError as error:
        raise SystemExit(f"xblick: the module of the message types cannot be imported: {error}") from None
    try:
        return lookup(name)
    except KeyError as error:
        raise SystemExit(f"xblick: {error.args[0]}") from None


def _node_of(z, key: str, given: str | None, timeout: float) -> str:
    """The node of a service or action key: ``given``, else the longest key of a node with parameters
    (parameters.find_nodes) that ``key`` lies below."""
    from .parameters import find_nodes

    if given:
        node = topics.check_name(given.strip("/"))
        if not key.startswith(node + "/"):
            raise SystemExit(f"xblick: {key} does not lie below the node {node}")
        return node
    below = [n for n in find_nodes(z, timeout) if key.startswith(n + "/")]
    if below:
        return max(below, key=len)
    raise SystemExit(f"xblick: no node with parameters that {key} lies below answered within {timeout:g} s: name it "
                     "with --node (a command goes to a node whose parameters answer), or use --read for a service "
                     "that changes nothing")


def _values(text: str, kind: type):
    from .msg import from_values
    from .parameters import ParameterError, parse_flow

    try:
        values = parse_flow(text)
        if not isinstance(values, dict):
            raise ValueError(f"a mapping {{field: value, ...}} expected, not {text!r}")
        return from_values(kind, values)
    except (ParameterError, ValueError) as error:
        raise SystemExit(f"xblick: {error}") from None


def _yaml_lines(value, indent: int = 0) -> list[str]:
    """Nested values (msg.to_values) as YAML block lines, as ros2's commands print a message."""
    from .parameters import text

    pad = "  " * indent

    def nested(v) -> bool:
        return (isinstance(v, dict) and bool(v)) or (isinstance(v, list) and any(isinstance(e, (dict, list))
                                                                               for e in v))

    def flow(v) -> str:
        if isinstance(v, dict):
            return "{" + ", ".join(f"{k}: {flow(e)}" for k, e in v.items()) + "}"
        if isinstance(v, list):
            return "[" + ", ".join(flow(e) for e in v) + "]"
        return text(v)

    if isinstance(value, dict) and value:
        lines = []
        for k, v in value.items():
            if nested(v):
                lines += [f"{pad}{k}:", *_yaml_lines(v, indent + 1)]
            else:
                lines.append(f"{pad}{k}: {flow(v)}")
        return lines
    if isinstance(value, list) and nested(value):
        lines = []
        for v in value:
            inner = _yaml_lines(v, indent + 1)
            lines += [f"{pad}- {inner[0].lstrip()}", *inner[1:]]
        return lines
    return [pad + flow(value)]


def _service(args) -> int:
    from . import msg
    from .services import ServiceClient

    key = topics.check_name(args.service.strip("/"))
    request_type, response_type = _type_of(msg.service_types, args.type, args.types)
    request = _values(args.values, request_type)
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        print("request:\n" + "\n".join(_yaml_lines(msg.to_values(request), 1)), flush=True)
        if args.read:
            node, name = key.rpartition("/")[::2]
            response = ServiceClient(z, node, args.timeout).read(name, request, response_type)
        else:
            node = _node_of(z, key, args.node, args.timeout)
            response = ServiceClient(z, node, args.timeout).command(key[len(node) + 1:], request, response_type)
        print("response:\n" + "\n".join(_yaml_lines(msg.to_values(response), 1)))
    return 0


def _action(args) -> int:
    from . import actions, msg

    key = topics.check_name(args.action.strip("/"))
    types = _type_of(actions.action_types, args.type, args.types)
    goal = _values(args.values, types.goal)
    with zsession.open_from_args(args, prog=f"xblick {args.command}") as z:
        node = _node_of(z, key, args.node, args.timeout)
        client = actions.ActionClient(z, node, key[len(node) + 1:], types, args.timeout)
        goal_id = msg.UUID.new()
        if args.feedback:
            client.on_feedback(lambda m: m.goal_id == goal_id and print(
                "Feedback:\n" + "\n".join(_yaml_lines(msg.to_values(m.feedback), 1)), flush=True))
        print("Sending goal:\n" + "\n".join(_yaml_lines(msg.to_values(goal), 1)), flush=True)
        try:
            try:
                client.send_goal(goal, goal_id=goal_id)
                print(f"Goal accepted with ID: {goal_id.hex}", flush=True)
                status, result = client.result(goal_id)
            except KeyboardInterrupt:  # also before the accept: the goal may have been accepted meanwhile
                ended = _cancel_after_interrupt(client, goal_id, args.timeout)
                if ended is None:
                    return 1
                status, result = ended
        finally:
            client.close()
        print("Result:\n" + "\n".join(_yaml_lines(msg.to_values(result), 1)))
        print(f"Goal finished with status: {msg.GoalStatus.NAMES.get(status, status)}")
    return 0 if status == msg.GoalStatus.STATUS_SUCCEEDED else 1


def _cancel_after_interrupt(client, goal_id, timeout: float):
    """The cancel of ``xblick action send_goal`` after Ctrl-C, sent with the goal's id even before its accept was
    seen, then the goal's end awaited for ``timeout`` s. A further Ctrl-C does not abort it: it says that the cancel
    goes on, which ends within the cancel's and the wait's timeouts. ``(status, result)``, or None when the goal has
    not ended in time (or was never accepted)."""
    import signal

    from . import msg

    def hold(signum, frame):
        print(f"xblick action: canceling the goal; waiting at most about {3 * timeout:g} s", file=sys.stderr, flush=True)

    previous = signal.signal(signal.SIGINT, hold)
    try:
        end = time.monotonic() + timeout
        # unknown: rejected, or the goal is still on its way (sent before the Ctrl-C): asked again until ``timeout``
        while (response := client.cancel(goal_id)).return_code == msg.CancelGoalResponse.ERROR_UNKNOWN_GOAL_ID:
            if time.monotonic() >= end:
                print(f"xblick action: the node has not known the goal within {timeout:g} s: it was not accepted",
                      file=sys.stderr)
                return None
            time.sleep(0.2)
        print(f"Canceling goal: {msg.CancelGoalResponse.NAMES.get(response.return_code, response.return_code)}",
              flush=True)
        try:
            return client.result(goal_id, timeout=timeout)
        except TimeoutError:
            print(f"xblick action: the goal has not ended within {timeout:g} s of the cancel", file=sys.stderr)
            return None
    finally:
        signal.signal(signal.SIGINT, previous)


RELAY = "xblick-relay"      # the relay program (github.com/xblick/xblick-relay)


def relay_program() -> str:
    """The relay program that ``xblick relay`` starts, looked for in this order and nowhere else:

    1. the installed package xblick-relay (the extra ``relay``): its ``xblick_relay.binary()``;
    2. ``xblick-relay`` on PATH (a CMake build of the relay repository).

    An installed xblick-relay without its program raises; the lookup does not go on to PATH then."""
    if importlib.util.find_spec("xblick_relay") is not None:
        return str(importlib.import_module("xblick_relay").binary())
    found = shutil.which(RELAY)
    if found is None:
        from .extras import missing_extra

        raise FileNotFoundError(missing_extra(f"{RELAY} not found: neither the package xblick-relay is installed nor "
                                              f"{RELAY} on PATH. xblick relay needs xblick-relay", "relay")
                                + "\nOr build it with CMake from https://github.com/xblick/xblick-relay and put its "
                                  "bin directory on PATH.")
    return found


def check_relay_line(program: str) -> None:
    """Fails unless the relay program speaks this version's protocol: the Durchblick version that its ``--version``
    names (``xblick-relay 0.5.0 xblick 0.6.0``, since xblick-relay 0.5.0) has this version's minor version. The relay
    is versioned on its own; RuntimeError names what to install."""
    from . import __version__

    line = __version__.rsplit(".", 1)[0]
    install = f"install an xblick-relay built for Durchblick {line}: pip install -U xblick-relay"
    try:
        done = subprocess.run([program, "--version"], capture_output=True, text=True, timeout=10, check=False)
        words = done.stdout.split()
    except (OSError, subprocess.TimeoutExpired) as error:
        raise RuntimeError(f"{program} --version failed ({error}); {install}") from None
    if done.returncode != 0 or len(words) != 4 or words[0] != RELAY or words[2] != "xblick":
        raise RuntimeError(f"{program} does not say which Durchblick version it speaks (--version; xblick-relay "
                           f"before 0.5.0 speaks 0.5), this xblick {__version__} needs {line}; {install}")
    if words[3].rsplit(".", 1)[0] != line:
        raise RuntimeError(f"{program} is xblick-relay {words[1]}, built for Durchblick {words[3]}: it speaks the "
                           f"protocol of {words[3].rsplit('.', 1)[0]}, this xblick {__version__} needs {line}; {install}")


def _relay(arguments: list[str]) -> int:
    """``xblick relay [arguments]``: replaces this process by the relay program, with the arguments as they stand
    (signals and the exit code are the relay's own), after check_relay_line."""
    try:
        program = relay_program()
        check_relay_line(program)
    except (FileNotFoundError, RuntimeError) as error:
        print(f"xblick relay: {error}", file=sys.stderr)
        return 1
    sys.stdout.flush()
    sys.stderr.flush()
    os.execv(program, [program, *arguments])


def build_parser(prog: str = "xblick") -> argparse.ArgumentParser:
    """The commands' parser (the terminal interface checks its ``xblick rerun`` command line with it)."""
    parser = argparse.ArgumentParser(prog=prog, description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)

    p = commands.add_parser("list", help="the camera streams (their info records), or with --traffic every topic")
    p.add_argument("prefix", nargs="?", default="", help="only keys below this prefix, e.g. test")
    p.add_argument("--seconds", type=float, default=2.0)
    p.add_argument("--traffic", action="store_true",
                   help="subscribe to every topic and show rates and sizes (makes publishers produce everything)")
    zsession.add_arguments(p)
    p.set_defaults(run=_list)

    for name, run, help_text in (("hz", _hz, "rate and latency of a camera stream"),
                                 ("snapshot", _snapshot, "save the next frame of a camera stream")):
        p = commands.add_parser(name, help=help_text)
        p.add_argument("stream", help="stream base, e.g. test/camera/color, or a ROS 2 topic with its leading /, e.g. "
                                      "/image_raw or /resize/image (an image or point cloud topic of any name)")
        if name == "snapshot":
            p.add_argument("output", help="image file (PNG keeps 16-bit depth)")
            p.add_argument("--timeout", type=float, default=5.0)
        else:
            p.add_argument("--seconds", type=float, default=0.0, help="stop after this time (default: never)")
        p.add_argument("--transport", choices=("auto", "compressed", "compressed_depth", "raw", "shm"),
                       default="auto",
                       help="auto: shared memory on the publisher's PC, else compressed (compressedDepth for an RVL "
                            "stream); raw: /<stream>/image_raw. A ROS topic: auto (the topic, or <topic>/compressed "
                            "or <topic>/compressedDepth when a publisher offers only that), raw (the topic), "
                            "compressed or compressed_depth (image_transport's topics of it)")
        zsession.add_arguments(p)
        p.set_defaults(run=run)

    p = commands.add_parser("test-camera", help="publish a moving test pattern")
    p.add_argument("--namespace", default="test")
    p.add_argument("--camera", default="camera")
    p.add_argument("--stream", default="color")
    p.add_argument("--frame-id", default=None, help="the images' frame id; with --pose the body frame's "
                                                         "(default: the stream's name, / as _, e.g. test_camera_color)")
    poses.add_pose_argument(p)
    p.add_argument("--size", type=int, nargs=2, default=(640, 480), metavar=("W", "H"))
    p.add_argument("--camera-info", default=None, metavar="FILE",
                   help="a ROS calibration file (camera_calibration's YAML) of --size, published as the file has it")
    p.add_argument("--hfov", type=float, default=None, metavar="DEG",
                   help="without --camera-info: a pinhole of this horizontal field of view")
    p.add_argument("--vfov", type=float, default=None, metavar="DEG",
                   help="... or of this vertical one (with none of the three: an assumed vertical field of view of "
                        f"{TEST_CAMERA_VFOV:g} degrees, said in the start line)")
    p.add_argument("--fps", type=float, default=15.0)
    add_cuda_device(p)
    zsession.add_arguments(p)
    p.set_defaults(run=_test_camera)

    p = commands.add_parser("cam", help="publish a live camera that FFmpeg opens: a V4L2 device, an RTSP or HTTP URL "
                                        "(needs xblick[cam])", description=cam.__doc__,
                            formatter_class=argparse.RawDescriptionHelpFormatter)
    cam.add_arguments(p)
    from .parameters import Parameters

    Parameters.add_arguments(p)
    zsession.add_arguments(p)
    p.set_defaults(run=lambda a, parser=p: _cam(a, parser))

    p = commands.add_parser("router", help="run a Zenoh router (the one every PC needs) from the Zenoh library inside "
                                           "the package, instead of zenohd; until Ctrl-C",
                            description=router.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--listen", nargs="+", default=[router.LISTEN], metavar="ENDPOINT",
                   help=f"where it listens (default {router.LISTEN}, as zenohd in the documentation)")
    p.add_argument("--connect", nargs="*", default=[], metavar="ENDPOINT",
                   help="the routers of other PCs to connect to (zenohd's -e), e.g. tcp/other-pc:7447")
    p.set_defaults(run=lambda a: router.serve(a.listen, a.connect))

    p = commands.add_parser("view", help="show camera streams in a browser or VLC, served as MJPEG over HTTP",
                            description=view.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("streams", nargs="*", metavar="STREAM",
                   help="the stream bases to show, e.g. test/camera/color (none: choose them and the viewer in a list "
                        "of the streams found, which prints the command that starts the same without it)")
    opener = p.add_mutually_exclusive_group()
    opener.add_argument("--browser", action="store_true",
                        help="open the grid page in the system's browser, all streams side by side (the default)")
    opener.add_argument("--vlc", action="store_true",
                        help="start VLC instead, one window per stream, with a rate hint measured from the frames")
    opener.add_argument("--no-player", action="store_true", help="start no player: serve and print the addresses")
    p.add_argument("--http", default=view.LISTEN, metavar="ADDRESS:PORT",
                   help=f"where the HTTP server listens (default {view.LISTEN}: this PC only). 0.0.0.0:{view.PORT} "
                        "opens it to the network WITHOUT A PASSWORD: anyone who can reach the address can watch")
    p.add_argument("--seconds", type=float, default=2.0, help="how long to wait for each stream's publisher")
    zsession.add_arguments(p)
    p.set_defaults(run=_view)

    p = commands.add_parser("diagnostics", help="how the cameras' publishers are doing (<camera>/diagnostics)")
    p.add_argument("prefix", nargs="?", default="", help="only cameras below this prefix, e.g. test")
    p.add_argument("--values", action="store_true", help="every value, not only level and message")
    p.add_argument("--seconds", type=float, default=0.0, help="stop after this time (default: never)")
    zsession.add_arguments(p)
    p.set_defaults(run=_diagnostics)

    p = commands.add_parser("rerun", help="show camera streams in the Rerun viewer (needs xblick[rerun])",
                            description=rerun_bridge.__doc__,
                            formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("streams", nargs="*",
                   help="stream bases to show, or ROS 2 image topics (a leading /, e.g. /resize/image) (nothing "
                        "named, neither streams nor any option below that names a topic: every stream, label image, "
                        "detections, bodies, IMU and diagnostics that answer, and the cameras that exist only as ROS "
                        "topics, below --prefix, looked for again every --report seconds)")
    p.add_argument("--points", action="append", metavar="BASE",
                   help="a point cloud stream to show as well, e.g. test/camera/points, or a ROS 2 PointCloud2 topic "
                        "(/velodyne_points) (repeat for more)")
    p.add_argument("--cloud-rate", type=float, default=5.0, help="point clouds per second sent to the viewer")
    p.add_argument("--stale-after", type=float, default=2.0,
                   help="clear bodies, boxes and masks whose topic sent nothing for this many seconds (a node that "
                        "stopped sends no empty result); raise it for a node slower than this, 0: keep them")
    p.add_argument("--detections", action="append", metavar="KEY",
                   help="a vision node's boxes (vision_msgs Detection2DArray or Detection3DArray) to show, "
                        "<camera>/<node>/<name>, e.g. test/camera/boxer/boxes_3d (repeat for more)")
    p.add_argument("--segmentation", action="append", metavar="KEY",
                   help="a label image stream (mono8 or mono16 ids, 0 none) to draw over its camera's image, "
                        "<camera>/<node>/<name>, e.g. test/camera/sam3/instances (repeat for more)")
    p.add_argument("--trajectory", action="append", metavar="KEY",
                   help="poses in the world (tf2_msgs/TFMessage) to draw as a path with axes at the newest, e.g. "
                        "test/camera/vslam/tf, and test/camera/tf to compare (repeat for more)")
    p.add_argument("--bodies", action="append", metavar="KEY",
                   help="body tracking results to draw as skeletons, <camera>/bodies (xblick-k4abt) or "
                        "<camera>/<node>/bodies (xblick-gem-x), e.g. test/camera/bodies (repeat for more)")
    p.add_argument("--imu", action="append", metavar="KEY",
                   help="a camera's IMU as time series, <camera>/imu, e.g. test/camera/imu (repeat for more)")
    p.add_argument("--diagnostics", action="append", metavar="KEY",
                   help="a camera's diagnostics as a text log and time series, <camera>/diagnostics (repeat for more)")
    p.add_argument("--no-transforms", action="append", metavar="CAMERA",
                   help="leave out this camera's tf_static and tf, which otherwise come with its streams and results "
                        "and place them in 3D, e.g. test/camera (repeat for more)")
    p.add_argument("--layout-after", type=float, default=2.0, metavar="SECONDS",
                   help="send the viewer its layout once, this long after the start, from what arrived by then; what "
                        "is added later appears in the viewer's data, not in the layout")
    p.add_argument("--name", default="rerun",
                   help="its name as a node: its parameters (the selection, live) are at xblick/<name>")
    p.add_argument("--no-ages", action="store_true",
                   help="leave out the rates and ages (rates/<topic> Hz, ages/<topic> and ages_received/<topic> ms, "
                        "the table ages_now)")
    p.add_argument("--prefix", default="", help="without a selection: only streams below this prefix, e.g. test")
    p.add_argument("--seconds", type=float, default=2.0, help="without a selection: how long to look for them")
    p.add_argument("--report", type=float, default=5.0, help="seconds between the frame-rate lines")
    viewer = p.add_mutually_exclusive_group()
    viewer.add_argument("--spawn", action="store_true", help="start a viewer on this machine (the default)")
    viewer.add_argument("--connect-viewer", metavar="URL",
                        help="send to a running viewer, e.g. rerun+http://<laptop>:9876/proxy (start it with: rerun)")
    viewer.add_argument("--serve", type=int, metavar="PORT", nargs="?", const=9876,
                        help="let viewers connect here (default port 9876)")
    viewer.add_argument("--save", metavar="FILE", help="write a recording (.rrd) instead")
    p.add_argument("--web", type=int, metavar="PORT", nargs="?", const=9090,
                   help="with --serve: also serve the web viewer (default port 9090)")
    zsession.add_arguments(p)
    p.set_defaults(run=lambda a, parser=p: _rerun(a, parser))

    p = commands.add_parser("param", help="a node's parameters (ROS 2's services): list, describe, get, set, dump")
    p.add_argument("--node", default=None, metavar="NAMESPACE/NAME", help="the node, e.g. test/camera")
    p.add_argument("--nodes", action="store_true", help="the nodes that offer parameters")
    p.add_argument("names", nargs="*", help="only these parameters (default: all)")
    what = p.add_mutually_exclusive_group()
    what.add_argument("--list", action="store_true", help="the names and values (the default)")
    what.add_argument("--get", action="store_true", help="the same")
    what.add_argument("--describe", action="store_true", help="with type, range, constraints, read-only")
    what.add_argument("--set", action="append", metavar="NAME:=VALUE", help="change (repeat; values as YAML scalars)")
    what.add_argument("--dump", default=None, metavar="FILE", help="write them as a ROS params file")
    p.add_argument("--atomically", action="store_true", help="with --set: all or none")
    p.add_argument("--timeout", type=float, default=2.0)
    zsession.add_arguments(p)
    p.set_defaults(run=_param)

    p = commands.add_parser("service", help="call a node's service (xblick.services), as ros2 service call")
    told = p.add_subparsers(dest="command_", required=True, metavar="command")
    q = told.add_parser("call", help="call a service once and print its response")
    q.add_argument("service", help="the service's key <node>/<name>, e.g. robot/policy/complete")
    q.add_argument("type", help="its type <package>/srv/<Name>, e.g. std_srvs/srv/Trigger")
    q.add_argument("values", nargs="?", default="{}",
                   help="the request as a YAML flow mapping, e.g. \"{reason: done}\" (default: {}, all defaults)")
    q.add_argument("--read", action="store_true",
                   help="the service changes nothing: asked again until it answers, also on a node without "
                        "parameters (default: a command, sent once to the node whose parameters answer)")
    _call_arguments(q)
    q.set_defaults(run=_service)

    p = commands.add_parser("action", help="send a goal to a node's action (xblick.actions), as ros2 action send_goal")
    told = p.add_subparsers(dest="command_", required=True, metavar="command")
    q = told.add_parser("send_goal", help="send a goal, wait for its result and print it (Ctrl-C cancels the goal)")
    q.add_argument("action", help="the action's key <node>/<action>, e.g. robot/policy/execute")
    q.add_argument("type", help="its type <package>/action/<Action>")
    q.add_argument("values", nargs="?", default="{}", help="the goal as a YAML flow mapping (default: {})")
    q.add_argument("-f", "--feedback", action="store_true", help="print the goal's feedback")
    _call_arguments(q)
    q.set_defaults(run=_action)

    p = commands.add_parser("mps", help="run NVIDIA's MPS control daemon for the nodes on this PC's GPU (mps.py)",
                            description=mps.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--pipe-dir", required=True,
                   help="the daemon's directory: the clients' CUDA_MPS_PIPE_DIRECTORY (short: it names Unix sockets)")
    p.add_argument("--log-dir", default=None, help="the daemon's log (default <pipe-dir>/log)")
    p.add_argument("--name", default=None, help="its name on Zenoh: xblick/<domain>/mps/<name> (default: the host's, "
                                                 f"here {mps.default_name()})")
    zsession.add_arguments(p)
    p.set_defaults(run=lambda a: mps.serve(a.pipe_dir, a.log_dir, a.name, a.connect, a.listen, a.config,
                                           a.zenoh_mode))

    p = commands.add_parser("record", help="the record and play node, recording the topics into MCAP files from its "
                                           "start (needs xblick[record]); plays too when told to",
                            description=recording.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--dir", required=True, help="where the files go (${VAR} and ~ expanded)")
    p.add_argument("--name", default="recorder", help="the recorder's name: its files' and its control topics' "
                                                      "(xblick/<name>/control, xblick/<name>/status)")
    p.add_argument("--paused", action="store_true", help="idle at the start: wait for a command (record, play) on "
                                                          "the control topic")
    p.add_argument("--namespace", default="*", help="only these robots' topics, e.g. robot (default: all)")
    p.add_argument("--prefix", default="", help="only streams and detections below this prefix")
    p.add_argument("--points", action="store_true", help="point clouds too (large; they come again from depth)")
    p.add_argument("--split-minutes", type=float, default=10.0, help="a new file after this time (0: one file)")
    p.add_argument("--compression", choices=("none", "lz4", "zstd"), default="lz4",
                   help="of the files' chunks (images are JPEG or PNG already: lz4 is cheap)")
    p.add_argument("--key", action="append", metavar="KEY_EXPR",
                   help="record exactly these key expressions (repeat for more), not what it finds")
    p.add_argument("--blocking", action="store_true",
                   help="for the keys of blocking publishers: block instead of dropping and check their counts at the "
                        "end (needs --key; the other keys are recorded dropping, unchecked)")
    p.add_argument("--log-time", choices=recording.LOG_TIMES, default="receive",
                   help="the messages' log time: when they came, or their own stamp (a simulation's time)")
    p.add_argument("--file", default=None, help="the file (relative to --dir; one, not split)")
    p.add_argument("--report", type=float, default=10.0, help="seconds between the status lines")
    zsession.add_arguments(p)
    p.set_defaults(run=_record)

    p = commands.add_parser("recorder", help="tell a running record and play node (xblick record, xblick play) "
                                             "to record, play, pause, resume, step or stop, or ask its status, over "
                                             "Zenoh; prints the result")
    told = p.add_subparsers(dest="command_", required=True, metavar="command")
    for command, text in (("record", "record into a new file"), ("stop", "stop recording or playing"),
                          ("pause", "pause the playback"), ("resume", "resume the playback"),
                          ("status", "the node's state"), ("play", "play recordings"),
                          ("step", "a playback in lockstep (--pace step) one step on: a frame by default")):
        q = told.add_parser(command, help=text)
        if command == "record":
            q.add_argument("--key", action="append", metavar="KEY_EXPR", help="record exactly these (repeat)")
            q.add_argument("--blocking", action="store_true",
                           help="block for blocking publishers, check their counts at stop")
            q.add_argument("--log-time", choices=recording.LOG_TIMES, default=None, help="receive (default) or header")
            q.add_argument("--file", default=None, help="the file, relative to the node's --dir")
        if command == "step":
            given = q.add_mutually_exclusive_group()
            given.add_argument("--frames", type=int, default=None, help="this many frames (log times)")
            given.add_argument("--until-ns", type=int, default=None, help="the frames up to this log time")
            given.add_argument("--key", default=None, help="up to the next message on this key (pattern)")
        if command == "play":
            q.add_argument("files", nargs="+", help="the recordings, relative to the node's --dir or absolute")
            q.add_argument("--prefix", default="", help="publish below this prefix (default: on the recorded topics)")
            q.add_argument("--rate", type=float, default=1.0, help="times the recorded pace")
            q.add_argument("--loop", action="store_true", help="from the beginning again at the end")
            q.add_argument("--key", action="append", metavar="KEY_EXPR",
                           help="only topics that match this key expression")
            q.add_argument("--commands", action="store_true",
                           help="also the channels that can move a robot (every channel that is not camera or "
                                "sensor data)")
            q.add_argument("--cuda-device", type=int, default=None, metavar="ORDINAL",
                           help="image streams also in a CUDA ring on this device")
            q.add_argument("--pace", choices=recording.PACES, default="wall",
                           help="the recorded pace (wall), or in lockstep: step commands, or a clock topic")
            q.add_argument("--clock", default=None, metavar="KEY",
                           help="with --pace clock: its rosgraph_msgs/Clock key")
            _add_video_arguments(q)
        q.add_argument("--name", default="recorder", help="the node's name")
        zsession.add_arguments(q)
        q.set_defaults(run=_recorder)

    p = commands.add_parser("play", help="the record and play node, playing MCAP recordings (needs "
                                         "xblick[record]) or videos (xblick[video]) at its start; runs until "
                                         "Ctrl-C or SIGTERM, as xblick record")
    p.add_argument("files", nargs="+", help="xblick record's files or rosbag2 MCAP bags (a bag's directory or its "
                                            ".mcap files), played one after another; or videos (any file that is not "
                                            "MCAP, an image directory or glob), played at once")
    p.add_argument("--dir", default=None, help="the node's directory: where it records to and finds files given "
                                               "over Zenoh (default: the first file's)")
    p.add_argument("--prefix", default="", help="publish below this prefix (default: on the recorded topics)")
    p.add_argument("--rate", type=float, default=1.0, help="times the recorded pace")
    p.add_argument("--loop", action="store_true")
    p.add_argument("--key", action="append", metavar="KEY_EXPR",
                   help="only topics that match this key expression, e.g. 'test/camera/*' (repeat for more)")
    p.add_argument("--commands", action="store_true",
                   help="also the channels that can move a robot (every channel that is not camera or sensor data) "
                        "without asking; without it, xblick play asks on a terminal and leaves them out without one")
    add_cuda_device(p)
    p.add_argument("--name", default="recorder", help="the node's name: its control topics "
                                                      "(xblick/<name>/control, xblick/<name>/status)")
    p.add_argument("--report", type=float, default=10.0, help="seconds between the status lines")
    p.add_argument("--exit", action="store_true", help="end when the playback has ended (and it does nothing else)")
    p.add_argument("--pace", choices=recording.PACES, default="wall",
                   help="wall: the recorded pace; step: a frame (one log time) per step command (xblick recorder "
                        "step); clock: up to the time of each rosgraph_msgs/Clock sample on --clock")
    p.add_argument("--clock", default=None, metavar="KEY", help="with --pace clock: the key of the clock")
    _add_video_arguments(p)
    zsession.add_arguments(p)
    p.set_defaults(run=_play)

    p = commands.add_parser("clean", help="the rings on this PC (/dev/shm/xblick-*) with their creators; which ones a "
                                          "killed publisher left behind, and with --remove remove those",
                            description=clean.__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("rings", nargs="*", metavar="RING",
                   help="only these rings, e.g. xblick-0123456789abcdef (default: every ring in /dev/shm)")
    p.add_argument("--remove", action="store_true",
                   help="remove the rings whose creator is gone and that no process maps (default: list only, with "
                        "what this would remove)")
    p.add_argument("--force", action="store_true",
                   help="with --remove and the rings named: also remove those named that have no creator record "
                        "(xblick 0.5.11 or older) and that no process maps, and those whose creator is gone but "
                        "that a reader still maps; never one whose creator lives or of another user")
    p.set_defaults(run=lambda a: clean.run(a.rings, a.remove, a.force))

    # main() hands `xblick relay ...` to the relay before this parser: argparse cannot pass options such as --help or
    # --stream through. The entry here lists the command in `xblick --help`.
    p = commands.add_parser("relay", add_help=False,
                            help=f"start {RELAY} with the arguments that follow (needs xblick[relay] or {RELAY} on "
                                 f"PATH); xblick relay --help: its options")
    p.add_argument("arguments", nargs=argparse.REMAINDER)
    p.set_defaults(run=lambda a: _relay(a.arguments))
    return parser


def _view(args) -> int:
    prog = f"xblick {args.command}"
    session = zsession.open_from_args(args, prog=prog)
    try:
        bases, player = args.streams, "vlc" if args.vlc else "none" if args.no_player else "browser"
        if not bases:
            # the options given (no streams, as there are none) without the viewer's, which the list chooses
            flags = ("--browser", "--vlc", "--no-player")
            rest = [o for o in GIVEN[1:] if not (o.startswith("--") and len(o) > 2
                                                     and any(f.startswith(o) for f in flags))]

            def command(chosen: list[str], viewer: str) -> list[str]:
                return [*prog.split(), *chosen, *view.PLAYER_OPTIONS[viewer], *rest]

            try:
                bases, player = view.choose_streams(session, args.seconds, command, default=player)
            except view.ViewError as error:
                print(f"{prog}: {error}", file=sys.stderr, flush=True)
                return 1
            print(f"{prog}: starting {', '.join(bases)} in "
                  + {"browser": "the browser", "vlc": "VLC", "none": "no viewer"}[player]
                  + "; the same without the list:", flush=True)
            print(shlex.join(command(bases, player)), flush=True)
        return view.run(session, bases, args.http, player, seconds=args.seconds)
    finally:
        session.close()


def main(argv=None) -> int:
    """The command line; without a command the terminal interface (tui.py)."""
    if argv is None:
        argv = sys.argv[1:]
    invoked = Path(sys.argv[0]).name if sys.argv and sys.argv[0] else ""
    prog = invoked if invoked in SCRIPTS else "xblick"
    if relay_command(argv):
        return _relay(argv[1:])
    if interface_command(argv):
        from . import tui  # Textual only for the interface: the commands start without importing it

        return tui.run(_interface_connection(argv, prog))
    args = parse(argv, prog)
    GIVEN[:] = argv  # as given: xblick cam and xblick view print the command that a list resolved to
    try:
        end_on_signals()  # SIGTERM and SIGINT as Ctrl-C, also as a background job of a script
        if held:  # a signal while it started (_signals.hold): it ends before it begins
            return _ended_while_starting(args.command, held[0])
        return args.run(args)
    except KeyboardInterrupt as interrupt:
        if args.command not in ONE_SHOT:
            return 0  # Ctrl-C or SIGTERM is a long-running command's normal end, also before its own handler
        if isinstance(interrupt, Terminated):  # SIGTERM, after the command's own cleanup: by SIGTERM, no traceback
            _end_by(signal.SIGTERM)
        raise  # Ctrl-C as before: a traceback, and Python ends by SIGINT
    except (TimeoutError, zsession.NoAnswer) as error:  # did not answer, or a command sent once: one line
        print(f"{prog} {args.command}: {error}", file=sys.stderr)
        return 1
    except (ValueError, ProtocolError) as error:
        if args.command not in ("hz", "snapshot"):  # a name or a stream that does not fit there: one line
            raise
        print(f"{prog} {args.command}: {error}", file=sys.stderr)
        return 1
    except RuntimeError as error:
        if args.command not in ("param", "recorder", "service", "action"):  # a node's refusal or "not sent" there; elsewhere a fault
            raise
        print(f"{prog} {args.command}: {error}", file=sys.stderr)
        return 1


GIVEN: list[str] = []  # main()'s arguments, the command first

# The commands that end on their own (a list, a measurement, a frame, a message to a node): Ctrl-C interrupts them
# (KeyboardInterrupt: a traceback, and Python ends by SIGINT, 130 in a shell), SIGTERM ends them by SIGTERM (143,
# without a traceback) after their cleanup; while they start, either ends them by that signal (143 or 130). Every
# other command except relay serves until it is stopped, and that is its normal end: exit code 0, also while it starts.
ONE_SHOT = frozenset({"list", "hz", "snapshot", "param", "recorder", "clean", "service", "action"})


def _ended_while_starting(command: str, signum: int) -> int:
    """The end of a command that got SIGTERM or SIGINT before it began (_signals.held): a long-running one ends with
    exit code 0, as on a later signal; a one-shot one (ONE_SHOT) ends by that signal, as an interrupted one does."""
    if command not in ONE_SHOT:
        return 0
    _end_by(signum)


def _end_by(signum: int):
    """Ends the process by the signal ``signum`` itself (its default action: 143 for SIGTERM, 130 for SIGINT in a
    shell, -15 or -2 in subprocess), its output written out first. Python's own end after a KeyboardInterrupt does
    the same with SIGINT."""
    sys.stdout.flush()
    sys.stderr.flush()
    signal.signal(signum, signal.SIG_DFL)
    os.kill(os.getpid(), signum)
    raise RuntimeError(f"signal {signum} did not end the process")  # not reached: its default action ends it


def _interface_connection(argv: list[str], prog: str):
    """The terminal interface's first connection from ``<prog> [--connect ...] [--listen ...] [--zenoh-mode ...]
    [--config FILE]``: none, this PC's router; with endpoints, a client unless it listens or --zenoh-mode peer (as
    the connect dialog: a peer reaches the other sessions directly, which over a tunnel it cannot)."""
    from .tui import Connection

    parser = argparse.ArgumentParser(prog=prog, description="the terminal interface; a command: " + prog + " -h")
    parser.add_argument("--connect", nargs="+", default=[], metavar="ENDPOINT")
    parser.add_argument("--listen", nargs="+", default=[], metavar="ENDPOINT")
    parser.add_argument("--zenoh-mode", choices=("peer", "client"), default=None)
    parser.add_argument("--config", default=None, metavar="FILE")
    args = parser.parse_args(argv)
    if not argv:
        return None
    mode = args.zenoh_mode or ("client" if args.connect and not args.listen else "peer")
    endpoints = lambda given: [zsession.endpoint(e) for e in given]  # noqa: E731 - host or host:port as the commands
    try:
        return Connection(endpoints(args.connect), endpoints(args.listen), args.config,
                          mode if not args.config else "peer")
    except (ValueError, FileNotFoundError) as error:
        parser.error(str(error))


def parse(argv: list[str], prog: str = "xblick") -> argparse.Namespace:
    """A command line's arguments, checked; a wrong one exits as argparse does (SystemExit 2, the reason on stderr)."""
    parser = build_parser(prog)
    args = parser.parse_args(argv)
    if args.command == "rerun" and args.web is not None and args.serve is None:
        parser.error("--web needs --serve")
    return args


if __name__ == "__main__":
    sys.exit(main())
