import threading

from communication_UR import PC_IP, PORT, ROBOT_IP, TargetExchange, create_server



def main():
    try:
        from camera_to_robot import camera_to_robot
    except ModuleNotFoundError as exc:
        raise SystemExit('Run calibration/xy_calibration.py first, then copy calibration/camera_to_robot.py to the repo root.') from exc
    from calculate import main as detect

    def transform(xyz, angle):
        x, y = camera_to_robot(xyz[0], xyz[1])
        return (x, y, xyz[2]), angle

    exchange = TargetExchange()
    with create_server(PC_IP, PORT, ROBOT_IP, exchange) as server:
        rpc = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': 0.1}, daemon=True)
        rpc.start()
        exchange.start()
        try:
            detect(exchange, transform)
        finally:
            exchange.disconnect()
            server.shutdown()
            rpc.join()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass

