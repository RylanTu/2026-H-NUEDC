import os

from maix import app, camera, display, image, pinmap, rtsp, time, touchscreen, uart

from ball_detector import ContrastDetector
from config_store import ConfigStore
from protocol import (
    FLAG_CONFIG_DIRTY,
    FLAG_ISP_LOCKED,
    FLAG_MENU_OPEN,
    FLAG_RTSP_OK,
    FLAG_TRACKING,
    FLAG_VALID,
    SetpointParser,
    encode_result,
    encode_setpoint_request,
)
from ui_menu import BLACK, LIGHT, MID, WHITE, ThresholdMenu


APP_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG_PATH = os.path.join(APP_DIR, "default_config.json")
USER_CONFIG_PATH = os.path.join(APP_DIR, "ball_config.json")
APP_VERSION = "0.1.8"


def init_uart(config):
    pinmap.set_pin_function("A18", "UART1_RX")
    pinmap.set_pin_function("A19", "UART1_TX")
    return uart.UART(config["uart"]["device"], config["uart"]["baudrate"])


def set_isp_auto(cam):
    cam.exp_mode(camera.AeMode.Auto)
    cam.awb_mode(camera.AwbMode.Auto)


def lock_current_isp(cam, store):
    exposure_us = int(cam.exposure())
    gain = int(cam.gain())
    wb_gain = list(cam.set_wb_gain())
    cam.exp_mode(camera.AeMode.Manual)
    cam.exposure(exposure_us)
    cam.gain(gain)
    cam.awb_mode(camera.AwbMode.Manual)
    cam.set_wb_gain(wb_gain)
    store.set(("isp", "locked"), True)
    store.set(("isp", "exposure_us"), exposure_us)
    store.set(("isp", "gain"), gain)
    store.set(("isp", "wb_gain"), wb_gain)


def apply_saved_isp(cam, config):
    isp = config["isp"]
    if not isp["locked"]:
        set_isp_auto(cam)
        return
    cam.exp_mode(camera.AeMode.Manual)
    cam.exposure(int(isp["exposure_us"]))
    cam.gain(int(isp["gain"]))
    cam.awb_mode(camera.AwbMode.Manual)
    cam.set_wb_gain(list(isp["wb_gain"]))


def create_stream_channel(det_cam, config, sensor_fps):
    stream_cfg = config["stream"]
    if not stream_cfg["enabled"]:
        return None
    return det_cam.add_channel(
        stream_cfg["width"],
        stream_cfg["height"],
        image.Format.FMT_YVU420SP,
        sensor_fps,
        3,
    )


def start_rtsp(stream_cam, config):
    stream_cfg = config["stream"]
    if stream_cam is None:
        return None, ""
    server = rtsp.Rtsp(
        "",
        stream_cfg["port"],
        stream_cfg["fps"],
        rtsp.RtspStreamType.RTSP_STREAM_H264,
        stream_cfg["bitrate"],
    )
    server.bind_camera(stream_cam)
    server.start()
    return server, server.get_url()


def build_flags(result, menu, rtsp_ok, store):
    flags = 0
    if result.valid:
        flags |= FLAG_VALID
    if result.tracking:
        flags |= FLAG_TRACKING
    if menu.open:
        flags |= FLAG_MENU_OPEN
    if rtsp_ok:
        flags |= FLAG_RTSP_OK
    if store.data["isp"]["locked"]:
        flags |= FLAG_ISP_LOCKED
    if store.dirty:
        flags |= FLAG_CONFIG_DIRTY
    return flags


def draw_overlay(img, config, result, candidates, fps, setpoint_mm, rtsp_url, camera_errors):
    cal = config["calibration"]
    contrast = config["contrast"]
    box_top = contrast["scan_y"] - contrast["box_half_height"]
    box_height = 2 * contrast["box_half_height"]
    img.draw_rect(
        contrast["x_min"],
        box_top,
        contrast["x_max"] - contrast["x_min"],
        box_height,
        LIGHT,
        2,
    )
    img.draw_line(
        contrast["x_min"],
        contrast["scan_y"],
        contrast["x_max"],
        contrast["scan_y"],
        MID,
        1,
    )
    img.draw_line(cal["x_left"], box_top, cal["x_left"], box_top + box_height, MID, 1)
    img.draw_line(cal["x_center"], box_top, cal["x_center"], box_top + box_height, WHITE, 2)
    img.draw_line(cal["x_right"], box_top, cal["x_right"], box_top + box_height, MID, 1)

    for candidate in candidates[:8]:
        img.draw_rect(candidate.x, candidate.y, candidate.w, candidate.h, MID, 1)
    if result.candidate is not None:
        selected = result.candidate
        img.draw_rect(selected.x, selected.y, selected.w, selected.h, WHITE, 3)
        img.draw_cross(int(result.filtered_px), int(selected.cy), WHITE, 12, 2)

    error_mm = setpoint_mm - result.position_mm
    img.draw_rect(0, 0, 542, 94, BLACK, -1)
    if result.valid:
        line1 = "BALL %7.1f mm  ERR %7.1f mm  V %7.1f mm/s" % (
            result.position_mm,
            error_mm,
            result.velocity_mm_s,
        )
    elif result.tracking:
        line1 = "PRED %7.1f mm  LOST %d" % (result.position_mm, result.misses)
    else:
        line1 = "BALL LOST - MCU must use invalid flag"
    line2 = "DET %5.1f fps  CONF %3d%%  CAMERR %d  V%s" % (
        fps,
        int(result.confidence),
        camera_errors,
        APP_VERSION,
    )
    if result.mode == 1:
        line3 = "EDGE L%d R%d MID%d S%d PAIR%d G%d B%d" % (
            result.edge_left,
            result.edge_right,
            int(0.5 * (result.edge_left + result.edge_right)),
            result.edge_strength,
            result.raw_count,
            result.reject_gate,
            int(result.buffer_fast),
        )
    else:
        line3 = "RAW %d OK %d  W%d H%d P%d F%d G%d" % (
            result.raw_count,
            len(candidates),
            result.reject_w,
            result.reject_h,
            result.reject_pixels,
            result.reject_fill,
            result.reject_gate,
        )
    img.draw_string(8, 7, line1, WHITE, 1.0, wrap=False)
    img.draw_string(8, 38, line2, LIGHT, 0.95, wrap=False)
    img.draw_string(8, 67, line3, LIGHT, 0.82, wrap=False)
    if rtsp_url:
        img.draw_rect(0, 400, 640, 28, BLACK, -1)
        img.draw_string(8, 404, rtsp_url, LIGHT, 0.75, wrap=False)


def main():
    print("Ball Balance Vision v" + APP_VERSION)
    store = ConfigStore(DEFAULT_CONFIG_PATH, USER_CONFIG_PATH)
    config = store.data
    camera_cfg = config["camera"]

    serial = init_uart(config)
    parser = SetpointParser()
    sequence = 0

    det_cam = camera.Camera(
        camera_cfg["detect_width"],
        camera_cfg["detect_height"],
        image.Format.FMT_GRAYSCALE,
        fps=camera_cfg["detect_fps"],
        buff_num=camera_cfg["detect_buffers"],
    )
    stream_cam = None
    try:
        stream_cam = create_stream_channel(
            det_cam,
            config,
            camera_cfg["detect_fps"],
        )
    except Exception as exc:
        print("RTSP camera channel disabled:", exc)
    det_cam.skip_frames(20)
    apply_saved_isp(det_cam, config)
    rtsp_server = None
    rtsp_url = ""
    rtsp_ok = False
    if stream_cam is not None:
        try:
            rtsp_server, rtsp_url = start_rtsp(stream_cam, config)
            rtsp_ok = rtsp_server is not None
            print("RTSP:", rtsp_url if rtsp_url else "disabled")
        except Exception as exc:
            print("RTSP disabled after startup error:", exc)

    disp = display.Display()
    try:
        touch = touchscreen.TouchScreen()
    except Exception as exc:
        print("Touchscreen unavailable:", exc)
        touch = None

    detector = ContrastDetector(config)
    menu = ThresholdMenu(store)
    display_period_ms = max(20, int(round(1000.0 / config["display"]["fps"])))
    last_display_ms = 0
    last_frame_us = time.ticks_us()
    fps_ema = 0.0
    fps_window_start_us = last_frame_us
    fps_window_frames = 0
    last_touch_ms = 0
    result = None
    camera_errors = 0

    try:
        while not app.need_exit():
            frame_start_us = time.ticks_us()
            raw_dt_s = max(0.0001, (frame_start_us - last_frame_us) / 1000000.0)
            dt_s = max(0.001, min(0.100, raw_dt_s))
            last_frame_us = frame_start_us
            try:
                img = det_cam.read()
                if img is None:
                    raise RuntimeError("camera returned no frame")
            except Exception as exc:
                camera_errors += 1
                if camera_errors % 50 == 1:
                    print("Camera read retry:", exc)
                time.sleep_ms(1)
                continue

            result, candidates = detector.process(img, dt_s)
            fps_window_frames += 1
            fps_elapsed_us = frame_start_us - fps_window_start_us
            if fps_elapsed_us >= 500000:
                fps_ema = fps_window_frames * 1000000.0 / fps_elapsed_us
                fps_window_frames = 0
                fps_window_start_us = frame_start_us

            try:
                incoming = serial.read(len=-1, timeout=0)
                for command in parser.feed(incoming):
                    store.set(("control", "setpoint_mm"), command["setpoint_mm"])
            except Exception as exc:
                if sequence % 200 == 0:
                    print("UART receive warning:", exc)

            setpoint_mm = config["control"]["setpoint_mm"]
            error_mm = setpoint_mm - result.position_mm
            flags = build_flags(result, menu, rtsp_ok, store)
            packet = encode_result(
                sequence,
                flags,
                result.position_mm,
                error_mm,
                result.velocity_mm_s,
                result.confidence,
                fps_ema,
            )
            try:
                serial.write(packet)
            except Exception as exc:
                if sequence % 200 == 0:
                    print("UART transmit warning:", exc)
            sequence = (sequence + 1) & 0xFFFF

            now_ms = time.ticks_ms()
            action = None
            if now_ms - last_touch_ms >= 25:
                action = menu.poll_touch(touch, disp.width(), disp.height(), result, now_ms)
                last_touch_ms = now_ms
            if action == "toggle_isp":
                try:
                    if config["isp"]["locked"]:
                        set_isp_auto(det_cam)
                        store.set(("isp", "locked"), False)
                        menu._set_message("ISP auto", now_ms)
                    else:
                        lock_current_isp(det_cam, store)
                        menu._set_message("ISP locked", now_ms)
                except Exception as exc:
                    menu._set_message("ISP failed: %s" % exc, now_ms, 2500)
            elif action == "setpoint_request":
                try:
                    serial.write(
                        encode_setpoint_request(
                            sequence,
                            config["control"]["setpoint_mm"],
                        )
                    )
                    menu._set_message("Target sent; wait MCU ACK", now_ms)
                except Exception as exc:
                    menu._set_message(
                        "Target send failed: %s" % exc,
                        now_ms,
                        2500,
                    )

            if now_ms - last_display_ms >= display_period_ms:
                draw_overlay(
                    img,
                    config,
                    result,
                    candidates,
                    fps_ema,
                    setpoint_mm,
                    rtsp_url,
                    camera_errors,
                )
                menu.draw(img, now_ms, config["isp"]["locked"])
                disp.show(img, image.Fit.FIT_FILL)
                last_display_ms = now_ms
    finally:
        try:
            if store.dirty:
                store.save()
        except Exception as exc:
            print("Final config save failed:", exc)
        try:
            if rtsp_server is not None:
                rtsp_server.stop()
        except Exception:
            pass
        try:
            if stream_cam is not None:
                stream_cam.close()
        except Exception:
            pass
        try:
            det_cam.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
