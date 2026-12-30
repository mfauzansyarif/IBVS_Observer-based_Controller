#!/usr/bin/env python3
"""Sisi SBC: terima tombol dari kendali_laptop.ps1 (UDP) -> /mavros/rc/override (mode STABILIZE).
TIDAK bisa arm/disarm. Paket berhenti > JEDA detik -> netral. Ctrl+C sebelum menjalankan SMC."""
import socket, sys, time

PORT, JEDA, ABAIKAN = 14999, 0.4, 65535      # ABAIKAN: channel lain tidak disentuh
DAYA = {1: 80, 2: 140, 3: 200}


def baca(data):
    """'KB maju samping naik yaw daya', arah -1/0/1 dan daya 1..3. Selain itu None."""
    try:
        p = data.decode('ascii').split()
        v = [int(x) for x in p[1:]]
    except ValueError:
        return None
    if len(p) != 6 or p[0] != 'KB' or any(abs(x) > 1 for x in v[:4]) or v[4] not in DAYA:
        return None
    return v


def channel(v):
    ch = [1500] * 6 + [ABAIKAN] * 12
    if v:
        d = DAYA[v[4]]
        ch[4], ch[5], ch[2], ch[3] = (1500 + x * d for x in v[:4])
    return ch


def main():
    import rclpy
    from mavros_msgs.msg import OverrideRCIn
    rclpy.init()
    node = rclpy.create_node('kendali_keyboard')
    time.sleep(1.5)
    if node.count_publishers('/mavros/rc/override') > 0:
        print('[STOP] Controller lain masih jalan. Ctrl+C T6 dulu.')
        node.destroy_node(); rclpy.shutdown(); return
    pub = node.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('0.0.0.0', PORT)); s.setblocking(False)
    v, t = None, -1e9
    print('Siap. Jalankan kendali_laptop.ps1 di laptop. Ctrl+C untuk keluar.')
    try:
        while rclpy.ok():
            while True:
                try:
                    b = baca(s.recvfrom(64)[0])
                except BlockingIOError:
                    break
                if b:
                    v, t = b, time.monotonic()
            if node.count_publishers('/mavros/rc/override') > 1:
                print('\n[STOP] Ada controller lain menyala.'); break
            hidup = time.monotonic() - t < JEDA
            ch = channel(v if hidup else None)
            pub.publish(OverrideRCIn(channels=ch))
            print(f'\rlaptop {"OK " if hidup else "-- "} maju {ch[4]} samping {ch[5]} naik {ch[2]} yaw {ch[3]}   ', end='', flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(10):
                pub.publish(OverrideRCIn(channels=channel(None))); time.sleep(0.05)
        except Exception as e:
            print('\n[PERINGATAN] netral gagal dikirim, DISARM di QGC:', e)
        print('\nSelesai.')
        if rclpy.ok():
            node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
