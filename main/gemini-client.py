import cv2
import json
import socket
import numpy as np
from ultralytics import YOLO

# 1. Load your trained PyTorch model directly on Jetson Orin GPU
model = YOLO("best.pt")

# 2. Flavor-matched BGR colors for OpenCV drawing (Blue, Green, Red)
FLAVOR_COLORS = {
    "rs-edel-vollmilch": (255, 120, 0),    # Blue
    "rs-haselnuss":      (0, 180, 0),      # Green
    "rs-joghurt":        (240, 240, 240),  # White
    "rs-knusperflakes":  (0, 200, 255),    # Yellow/Gold
    "rs-knusperkeks":    (30, 80, 160),    # Brown
    "rs-marzipan":       (0, 0, 240),      # Red
    "rs-nugat":          (180, 60, 100),   # Indigo/Purple
    "rs-salted-caramel": (0, 140, 255),    # Orange
}

# 3. Calibrated 4 corners of your workspace in CAMERA PIXELS (Top-Left, Top-Right, Bottom-Right, Bottom-Left)
WORKSPACE_PIXELS = np.array([
    [130, 175],   # Top-Left (u, v)
    [1038, 197],  # Top-Right (u, v)
    [991, 573],   # Bottom-Right (u, v)
    [167, 554]    # Bottom-Left (u, v)
], dtype=np.float32)

# 4. Physical dimensions of the 4 workspace corners (550 mm wide x 250 mm tall)
WORKSPACE_SIZE_MM = np.array([
    [0.0,   0.0],    # Top-Left
    [550.0, 0.0],    # Top-Right
    [550.0, 250.0],  # Bottom-Right
    [0.0,   250.0]   # Bottom-Left
], dtype=np.float32)

# 5. Origin pixel (u, v) where (X, Y) = (0.0, 0.0) mm
# Right -> +X | Left -> -X | Above -> +Y | Below -> -Y
ORIGIN_PIXEL = [584, 374]

# 6. TCP Client Configuration (Connects to C team's TCP server on port 5005)
SERVER_IP = "192.168.2.107"   # IP address of the C team's machine running the server
SERVER_PORT = 5005
CONNECT_TIMEOUT = 0.5         # Seconds to wait when checking if server exists

tcp_client = None

def ensure_connected():
    """Checks if TCP server on SERVER_IP:5005 exists and connects if not already connected."""
    global tcp_client
    if tcp_client is not None:
        return True
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(CONNECT_TIMEOUT)
        sock.connect((SERVER_IP, SERVER_PORT))
        sock.settimeout(None)
        tcp_client = sock
        print(f"[NET] Connected to C server at {SERVER_IP}:{SERVER_PORT}")
        return True
    except Exception as e:
        print(f"[NET] Server {SERVER_IP}:{SERVER_PORT} not reachable ({e})")
        return False

def send_pick_and_place(pick_item, place_xy_mm):
    """Sends both PICK and PLACE coordinates to the TCP server on port 5005 if it exists."""
    global tcp_client
    payload = {
        "command": "PICK_AND_PLACE",
        "flavor": pick_item["flavor"],
        "pick_x_mm": pick_item["robot_xy_mm"][0],
        "pick_y_mm": pick_item["robot_xy_mm"][1],
        "place_x_mm": round(place_xy_mm[0], 1),
        "place_y_mm": round(place_xy_mm[1], 1),
        "confidence": pick_item["conf"]
    }
    message = (json.dumps(payload) + "\n").encode("utf-8")

    # Try sending (with one automatic reconnect attempt if the server restarted)
    for attempt in range(2):
        if not ensure_connected():
            print(f"[NOT SENT - NO SERVER] {payload}")
            return False
        try:
            tcp_client.sendall(message)
            print(f"[SENT -> {SERVER_IP}:{SERVER_PORT}] {payload}")
            return True
        except Exception as e:
            print(f"[NET] Connection lost ({e}), retrying...")
            try:
                tcp_client.close()
            except Exception:
                pass
            tcp_client = None

    print(f"[FAILED TO SEND] {payload}")
    return False

def compute_homography(src_pixels, dst_mm, origin_px):
    h_mat = cv2.getPerspectiveTransform(src_pixels, dst_mm)
    poly = src_pixels.reshape((-1, 1, 2)).astype(np.int32)
    pt = np.array([[[float(origin_px[0]), float(origin_px[1])]]], dtype=np.float32)
    origin_raw = cv2.perspectiveTransform(pt, h_mat)[0][0]
    return h_mat, poly, (float(origin_raw[0]), float(origin_raw[1]))

H_MATRIX, WORKSPACE_POLY, ORIGIN_OFFSET_MM = compute_homography(
    WORKSPACE_PIXELS, WORKSPACE_SIZE_MM, ORIGIN_PIXEL
)

def pixel_to_robot(u, v):
    """Converts camera pixel (u, v) into Cartesian robot coordinates (X, Y) in mm:
    Right = +X, Left = -X, Up (above origin) = +Y, Down (below origin) = -Y.
    """
    pt = np.array([[[u, v]]], dtype=np.float32)
    transformed = cv2.perspectiveTransform(pt, H_MATRIX)[0][0]
    rx = float(transformed[0]) - ORIGIN_OFFSET_MM[0]
    ry = ORIGIN_OFFSET_MM[1] - float(transformed[1])
    return rx, ry

# Interactive state
mouse_pos = [0, 0]
show_grid = True          # [g] Toggle 100px ruler grid
cursor_in_mm = False      # [m] Toggle cursor readout between Pixels and Converted mm
pick_place_mode = False   # [p] Two-step Pick (click chocolate) -> Place (click target)
selected_pick = None      # Stores locked-in pick chocolate dict while waiting for Place click

calib_mode = None         # None | "full_5pt" | "origin_only"
calib_points = []
current_detections = []   # Holds latest frame detections for cursor hit-testing
status_flash = ("", (0, 255, 0), 0)  # (message, color, frames_remaining)

def find_hovered_chocolate(mx, my, detections):
    """Returns the chocolate detection currently under cursor (mx, my), or None."""
    for item in detections:
        x1, y1, x2, y2 = item["bbox"]
        if x1 <= mx <= x2 and y1 <= my <= y2:
            return item
    return None

def on_mouse(event, x, y, flags, param):
    global WORKSPACE_PIXELS, ORIGIN_PIXEL, H_MATRIX, WORKSPACE_POLY, ORIGIN_OFFSET_MM
    global calib_mode, calib_points, selected_pick, status_flash
    mouse_pos[0], mouse_pos[1] = x, y

    if event == cv2.EVENT_LBUTTONDOWN:
        if calib_mode == "full_5pt":
            calib_points.append([x, y])
            step_names = ["Top-Left", "Top-Right", "Bottom-Right", "Bottom-Left", "Origin (0,0)"]
            print(f"Point {len(calib_points)}/5 ({step_names[len(calib_points)-1]}): [{x}, {y}]")
            if len(calib_points) == 5:
                WORKSPACE_PIXELS = np.array(calib_points[:4], dtype=np.float32)
                ORIGIN_PIXEL = calib_points[4]
                H_MATRIX, WORKSPACE_POLY, ORIGIN_OFFSET_MM = compute_homography(
                    WORKSPACE_PIXELS, WORKSPACE_SIZE_MM, ORIGIN_PIXEL
                )
                calib_mode = None
                print("\nCalibration complete! Paste these into your script to save permanently:")
                print(f"WORKSPACE_PIXELS = np.array({repr(WORKSPACE_PIXELS.tolist())}, dtype=np.float32)")
                print(f"ORIGIN_PIXEL = {ORIGIN_PIXEL}")
        elif calib_mode == "origin_only":
            ORIGIN_PIXEL = [x, y]
            H_MATRIX, WORKSPACE_POLY, ORIGIN_OFFSET_MM = compute_homography(
                WORKSPACE_PIXELS, WORKSPACE_SIZE_MM, ORIGIN_PIXEL
            )
            calib_mode = None
            print(f"\nNew Origin (0, 0) set at pixel: {ORIGIN_PIXEL}")
        elif pick_place_mode:
            # Step 1: Select chocolate to PICK
            if selected_pick is None:
                hovered = find_hovered_chocolate(x, y, current_detections)
                if hovered is not None:
                    selected_pick = hovered
                    rx, ry = hovered["robot_xy_mm"]
                    print(f"[PICK LOCKED] {hovered['flavor']} at ({rx:+.1f}, {ry:+.1f}) mm -> Now click PLACE location.")
                else:
                    print("[PICK MODE] Click directly on a highlighted chocolate box first.")
            # Step 2: Select PLACE location with cursor & transmit both
            else:
                place_x, place_y = pixel_to_robot(x, y)
                sent_ok = send_pick_and_place(selected_pick, (place_x, place_y))
                if sent_ok:
                    status_flash = (f"SENT PICK+PLACE TO {SERVER_IP}:{SERVER_PORT}!", (0, 255, 0), 25)
                else:
                    status_flash = (f"NO SERVER AT {SERVER_IP}:{SERVER_PORT} (LOGGED)", (0, 140, 255), 25)
                selected_pick = None  # Reset for next pick-and-place pair
        else:
            rx, ry = pixel_to_robot(x, y)
            print(f"Clicked pixel [{x}, {y}] -> Robot ({rx:+.1f}, {ry:+.1f}) mm")

def draw_pixel_grid(img, step=100):
    h, w = img.shape[:2]
    for x in range(step, w, step):
        cv2.line(img, (x, 0), (x, h), (90, 90, 90), 1)
        cv2.putText(img, str(x), (x + 3, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    for y in range(step, h, step):
        cv2.line(img, (0, y), (w, y), (90, 90, 90), 1)
        cv2.putText(img, str(y), (5, y - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)

def draw_clean_text(img, text, x, y, color, scale=0.55):
    """Draws clean text directly on the frame with a subtle thin outline."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(img, text, (x, y), font, scale, (20, 20, 20), 3, cv2.LINE_AA)
    cv2.putText(img, text, (x, y), font, scale, color, 1, cv2.LINE_AA)

def gstreamer_pipeline(capture_width=1920, capture_height=1080, framerate=30):
    return (
        "v4l2src device=/dev/video0 io-mode=2 ! "
        "image/jpeg, "
        "width=(int)%d, height=(int)%d, "
        "framerate=(fraction)%d/1 ! "
        "nvv4l2decoder mjpeg=1 ! "
        "nvvidconv ! video/x-raw, format=(string)BGRx ! "
        "videoconvert ! video/x-raw, format=(string)BGR ! "
        "appsink max-buffers=1 drop=true sync=false"
        % (capture_width, capture_height, framerate)
    )

cap = cv2.VideoCapture(gstreamer_pipeline(), cv2.CAP_GSTREAMER)

if not cap.isOpened():
    print("ERROR: Could not open camera")
else:
    print(f"Camera opened on Jetson Orin GPU! TCP Client target: {SERVER_IP}:{SERVER_PORT}")
    print("Controls: [p] Pick & Place mode | [r] Reset Pick | [c] 4 corners + Origin | [o] Set Origin | [m] px/mm | [SPACE] Print | [g] Grid | [q] Quit")
    callback_registered = False

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("Failed to read frame")
                break

            results = model.predict(frame, imgsz=1920, conf=0.55, device=0, verbose=False)
            annotated = frame.copy()

            if show_grid:
                draw_pixel_grid(annotated, step=100)

            # Draw active workspace boundary in yellow
            cv2.polylines(annotated, [WORKSPACE_POLY], isClosed=True, color=(0, 255, 255), thickness=2)

            # Draw active Origin (0, 0) crosshair
            ox, oy = int(ORIGIN_PIXEL[0]), int(ORIGIN_PIXEL[1])
            cv2.drawMarker(annotated, (ox, oy), (255, 0, 255), cv2.MARKER_CROSS, 24, 2)
            draw_clean_text(annotated, "Origin (0,0)", ox - 45, oy + 22, (255, 180, 255), scale=0.52)

            # Draw in-progress calibration points
            for idx, pt in enumerate(calib_points):
                lbl = "ORIGIN" if idx == 4 else f"P{idx+1}"
                cv2.circle(annotated, tuple(pt), 6, (0, 165, 255), -1)
                draw_clean_text(annotated, lbl, pt[0] + 8, pt[1], (0, 165, 255), scale=0.55)

            detections_list = []

            for box in results[0].boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                cx = (x1 + x2) / 2.0
                cy = (y1 + y2) / 2.0

                if cv2.pointPolygonTest(WORKSPACE_POLY, (cx, cy), False) < 0:
                    continue

                cls_name = model.names[int(box.cls[0])]
                conf = float(box.conf[0])
                robot_x, robot_y = pixel_to_robot(cx, cy)

                detections_list.append({
                    "flavor": cls_name,
                    "conf": round(conf, 2),
                    "bbox": (int(x1), int(y1), int(x2), int(y2)),
                    "pixel_xy": (int(cx), int(cy)),
                    "robot_xy_mm": (round(robot_x, 1), round(robot_y, 1))
                })

            current_detections = detections_list
            hovered_item = (
                find_hovered_chocolate(mouse_pos[0], mouse_pos[1], detections_list)
                if (pick_place_mode and selected_pick is None)
                else None
            )

            # Draw detections
            for item in detections_list:
                x1, y1, x2, y2 = item["bbox"]
                cx, cy = item["pixel_xy"]
                rx, ry = item["robot_xy_mm"]
                cls_name = item["flavor"]

                is_hovered = (hovered_item is item)
                if is_hovered:
                    box_color = (255, 255, 0)  # Cyan highlight
                    thickness = 4
                    label = f"1. PICK -> {cls_name} ({rx:+.0f}, {ry:+.0f}mm)"
                    cv2.drawMarker(annotated, (cx, cy), (255, 255, 0), cv2.MARKER_TILTED_CROSS, 18, 2)
                else:
                    box_color = FLAVOR_COLORS.get(cls_name, (0, 255, 0))
                    thickness = 2
                    label = f"{cls_name} ({rx:+.0f}, {ry:+.0f}mm)"

                cv2.rectangle(annotated, (x1, y1), (x2, y2), box_color, thickness)
                cv2.circle(annotated, (cx, cy), 5, (0, 0, 255), -1)
                draw_clean_text(annotated, label, x1, y1 - 8, box_color, scale=0.55)

            # If Step 1 (PICK) is locked in, draw visual anchor + live trajectory line to cursor (PLACE)
            if pick_place_mode and selected_pick is not None:
                px, py = selected_pick["pixel_xy"]
                prx, pry = selected_pick["robot_xy_mm"]
                mx, my = mouse_pos[0], mouse_pos[1]
                plx, ply = pixel_to_robot(mx, my)

                # Highlight locked pick point
                cv2.circle(annotated, (px, py), 12, (255, 255, 0), 3)
                draw_clean_text(annotated, f"PICK: {selected_pick['flavor']} ({prx:+.1f}, {pry:+.1f}mm)",
                                px + 14, py - 10, (255, 255, 0), scale=0.58)

                # Arrow from Pick to Cursor Place point
                cv2.arrowedLine(annotated, (px, py), (mx, my), (0, 255, 0), 2, tipLength=0.04)

                # Target reticle at cursor for Place
                cv2.drawMarker(annotated, (mx, my), (0, 255, 0), cv2.MARKER_CROSS, 26, 2)
                cv2.circle(annotated, (mx, my), 14, (0, 255, 0), 2)
                draw_clean_text(annotated, f"2. PLACE ({plx:+.1f}, {ply:+.1f}mm)",
                                mx + 16, my + 6, (0, 255, 0), scale=0.58)

            # Top-left HUD readout
            msg_text, msg_color, msg_frames = status_flash
            if calib_mode == "full_5pt":
                prompts = ["1/5: Top-Left", "2/5: Top-Right", "3/5: Bottom-Right", "4/5: Bottom-Left", "5/5: Click ORIGIN (0,0)"]
                hud_text = f"CALIBRATING - Click {prompts[len(calib_points)]}"
                hud_color = (0, 165, 255)
            elif calib_mode == "origin_only":
                hud_text = "SET ORIGIN - Click anywhere to set (0, 0) mm"
                hud_color = (255, 0, 255)
            elif msg_frames > 0:
                hud_text = msg_text
                hud_color = msg_color
                status_flash = (msg_text, msg_color, msg_frames - 1)
            elif pick_place_mode:
                if selected_pick is None:
                    if hovered_item:
                        rx, ry = hovered_item["robot_xy_mm"]
                        hud_text = f"STEP 1 [PICK]: Click {hovered_item['flavor']} ({rx:+.1f}, {ry:+.1f}mm)"
                    else:
                        hud_text = "STEP 1 [PICK]: Hover & click a chocolate box"
                    hud_color = (255, 255, 0)
                else:
                    plx, ply = pixel_to_robot(mouse_pos[0], mouse_pos[1])
                    hud_text = f"STEP 2 [PLACE]: Click drop spot ({plx:+.1f}, {ply:+.1f}mm)  [press 'r' to cancel]"
                    hud_color = (0, 255, 0)
            elif cursor_in_mm:
                rx, ry = pixel_to_robot(mouse_pos[0], mouse_pos[1])
                hud_text = f"Cursor [MM]: ({rx:+.1f}, {ry:+.1f}) mm  [press 'm' for px]"
                hud_color = (0, 255, 0)
            else:
                hud_text = f"Cursor [PX]: ({mouse_pos[0]}, {mouse_pos[1]})  [press 'm' for mm]"
                hud_color = (255, 255, 0)

            draw_clean_text(annotated, hud_text, 15, 42, hud_color, scale=0.68)

            cv2.imshow("YOLO Workspace", annotated)

            if not callback_registered:
                cv2.setMouseCallback("YOLO Workspace", on_mouse)
                callback_registered = True

            key = cv2.waitKey(1) & 0xFF
            if key == ord("p"):
                pick_place_mode = not pick_place_mode
                selected_pick = None
                calib_mode = None
                print(f"\nPick & Place Mode: {'ON (1. Click chocolate -> 2. Click place target)' if pick_place_mode else 'OFF'}")
            elif key in (ord("r"), 27):  # 'r' or ESC cancels current pick selection
                if selected_pick is not None:
                    selected_pick = None
                    print("[PICK CANCELLED] Select a chocolate again.")
            elif key == ord("m"):
                cursor_in_mm = not cursor_in_mm
            elif key == ord("c"):
                calib_mode = "full_5pt"
                pick_place_mode = False
                selected_pick = None
                calib_points = []
                print("\n5-point calibration started: click TL, TR, BR, BL corners, then click Origin (0, 0).")
            elif key == ord("o"):
                calib_mode = "origin_only"
                pick_place_mode = False
                selected_pick = None
                print("\nClick any point on the workspace to set it as Origin (0, 0) mm.")
            elif key == ord(" "):
                print("\n--- Current Workspace Detections ---")
                if not detections_list:
                    print("No chocolates detected inside workspace.")
                for item in detections_list:
                    rx, ry = item["robot_xy_mm"]
                    print(f"{item['flavor']}: ({rx:+.1f}, {ry:+.1f}) mm | pixel {item['pixel_xy']} (conf {item['conf']})")
            elif key == ord("g"):
                show_grid = not show_grid
            elif key == ord("q"):
                break
    finally:
        if tcp_client is not None:
            tcp_client.close()
        cap.release()
        cv2.destroyAllWindows()
