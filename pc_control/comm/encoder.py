import math


def move_angles_centideg(angles_rad):
    """Return the three angles exactly as they will appear in a $M frame."""
    return tuple(
        max(-18000, min(18000, round(math.degrees(float(angles_rad[i])) * 100)))
        for i in range(3)
    )


def encode_move(seq: int, angles_rad) -> str:
    """
    Encode joint angles thành lệnh $M cho STM32.

    angles_rad: iterable [Motor 1, Motor 2, Motor 3, Motor 4] theo radian
      Motor 1 → angle1 (xoay đế)
      Motor 2 → angle2 (vai)
      Motor 3 → angle3 (khuỷu)
      Motor 4 → dự phòng, chưa gửi (firmware chưa hỗ trợ M4)

    Trả về chuỗi "$M,{seq},{a1},{a2},{a3}\n" sẵn sàng gửi qua serial.
    Góc được làm tròn sang centidegree (×100), clamp [-18000, 18000].
    seq tự động wrap 0–255.
    """
    a1, a2, a3 = move_angles_centideg(angles_rad)
    s = int(seq) & 0xFF
    return f"$M,{s},{a1},{a2},{a3}\n"


def encode_home(seq: int, *, save: bool) -> str:
    """Encode a Set Home request or a read-only Home query."""
    suffix = "" if save else ",GET"
    return f"$H,{int(seq) & 0xFF}{suffix}\n"


def decode_response(line: str) -> dict | None:
    """
    Parse một dòng phản hồi từ STM32.

    Hỗ trợ:
      $A,<seq>                       → {"type": "ACK",  "seq": int}
      $D,<seq>,<a1>,<a2>,<a3>        → {"type": "DONE", "seq": int,
                                         "angles_centideg": [a1, a2, a3]}
      $E,<seq>,<CODE>                → {"type": "ERR",  "seq": int, "code": str}

    Trả về None nếu dòng không hợp lệ hoặc không nhận ra.
    """
    line = line.strip()
    if not line.startswith("$") or len(line) < 3:
        return None

    parts = line.split(",")
    tag = parts[0]  # "$A", "$D", "$E"

    try:
        if tag == "$A" and len(parts) == 2:
            return {"type": "ACK", "seq": int(parts[1])}

        if tag == "$D" and len(parts) == 5:
            return {
                "type": "DONE",
                "seq": int(parts[1]),
                "angles_centideg": [int(parts[2]), int(parts[3]), int(parts[4])],
            }

        if tag == "$E" and len(parts) == 3:
            return {"type": "ERR", "seq": int(parts[1]), "code": parts[2]}

    except (ValueError, IndexError):
        pass

    return None
