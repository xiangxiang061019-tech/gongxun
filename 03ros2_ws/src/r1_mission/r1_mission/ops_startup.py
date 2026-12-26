"""Freeze the OPS geometry and synchronize op 18 before admitting a real run."""
import time

from .ops_settings import load_ops_calibration, stationary_velocity, stop_problem


def invalidate_origin(node):
    node._bench.invalidate()
    node._planned_path = node._planned_zone = None
    node._legs = []
    node._route_length_m = 0.
    node.drive._sweep_cache = {}
    node.drive.field = None
    with node._ops_lock:
        node._ops_corrector.initialized = False
        node._ops_corrector.history.clear()
        node._last_absolute_ops = None


def refresh_geometry(node):
    """Read only at idle transaction boundaries. A run owns a single immutable copy."""
    cfg = load_ops_calibration()
    previous = getattr(node, "_ops_settings", None)
    boot = getattr(node, "_ops_boot", 0)
    if ((previous is not None and previous != cfg)
            or getattr(node, "_geometry_boot", 0) != boot):
        invalidate_origin(node)
    node._geometry_boot = boot
    node._ops_settings = cfg
    node.drive.ops_mount_yaw_deg = cfg.ops_mount_yaw_deg
    return cfg


def _check(node, boot, now):
    if (node.stage != "SYNC_OPS" or getattr(node, "_bench_busy", False)
            or getattr(node.drive.segment_client, "_token", 0)
            or getattr(node.drive, "unconfirmed_goal", False)):
        raise RuntimeError("存在任务、工位操作或未释放的运动段，禁止同步倍率")
    if reason := node._drive_stop_reason():
        raise RuntimeError(reason)
    diag = node._latest_base_diag or {}
    if reason := stop_problem(diag, now - node._dock_diag_at):
        raise RuntimeError(reason)
    if (boot != node._ops_boot or diag.get("restart") or diag.get("pose_valid") != "True"
            or diag.get("motion_blocker")):
        raise RuntimeError("下位机重启或 OPS 未就绪，请停稳后重新启动")
    sample = node._odometry
    if (sample is None or not 0. <= now - sample.stamp <= .20
            or not stationary_velocity(sample.velocity)):
        raise RuntimeError("发车同步需要新鲜且静止的 OPS 反馈")
    return sample


def _standstill(node, boot, since, clock):
    """Distinct accepted /odom frames spanning 100 ms, with no intervening motion."""
    first = None
    while (now := clock.monotonic()) - since < 1.2:
        sample = _check(node, boot, now)
        if getattr(node, "_ops_unsettled_at", -1.) >= since:
            raise RuntimeError("倍率同步期间检测到底盘移动，已阻止发车")
        if sample.stamp > since:
            if first is None:
                first = sample.stamp
            if sample.stamp - first >= .100:
                return sample.stamp - first
        if not node._wait_cancelable(.010):
            raise RuntimeError("倍率同步已取消")
    raise RuntimeError("等待新鲜静止 /odom 超时，未允许发车")


def synchronize(node, cfg, *, clock=time):
    """Called only by the pre-start owner of the process-wide bus lease."""
    client = node._ops_scale_client
    boot = node._ops_boot
    if not client.wait_for_service(timeout_sec=1.5):
        raise RuntimeError("r1_base motor_debug 不可用，未同步 OPS 距离倍率")
    _standstill(node, boot, clock.monotonic(), clock)
    req = cfg.request(node._ops_request_type)
    _check(node, boot, clock.monotonic())
    future = client.call_async(req)
    if not node._wait_future(future, 2.):
        future.cancel()
        raise RuntimeError("OPS 倍率服务超时或已取消")
    reply = future.result()
    if reply is None or not reply.success:
        raise RuntimeError("OPS 倍率下发失败 " + str(getattr(reply, "message", "")))
    accepted = clock.monotonic()
    span = _standstill(node, boot, accepted, clock)
    node._ops_synced_boot = boot
    return dict(cfg.snapshot(), status="queued", synced_at=clock.time(),
                service_message=str(reply.message), fresh_odom_ms=round(span*1000, 3),
                lower_uptime_ms=int(node._latest_base_diag["lower_uptime_ms"]))
