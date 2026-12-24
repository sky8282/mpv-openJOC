import CoreMotion
import Darwin
import Foundation

struct Config {
    var host: String = "127.0.0.1"
    var port: UInt16 = 17650
    var hz: Double = 60.0
    var invertYaw: Bool = false
    var invertPitch: Bool = false
    var invertRoll: Bool = false
    var modeFlag: UInt32 = 0
    var debug: Bool = false
}

func parseArgs() -> Config {
    var cfg = Config()
    let args = CommandLine.arguments
    var i = 1
    while i < args.count {
        switch args[i] {
        case "--host":
            if i + 1 < args.count {
                cfg.host = args[i + 1]
                i += 1
            }
        case "--port":
            if i + 1 < args.count, let p = UInt16(args[i + 1]) {
                cfg.port = p
                i += 1
            }
        case "--hz":
            if i + 1 < args.count, let h = Double(args[i + 1]), h > 0 {
                cfg.hz = min(max(h, 5.0), 120.0)
                i += 1
            }
        case "--mode":
            if i + 1 < args.count {
                let m = args[i + 1].lowercased()
                if m == "airpods" {
                    cfg.modeFlag = 1 << 3
                } else if m == "fixed" {
                    cfg.modeFlag = 1 << 4
                }
                i += 1
            }
        case "--invert-yaw":
            cfg.invertYaw = true
        case "--invert-pitch":
            cfg.invertPitch = true
        case "--invert-roll":
            cfg.invertRoll = true
        case "--debug":
            cfg.debug = true
        case "-h", "--help":
            print("Usage: airpods-joc-udp [--host 127.0.0.1] [--port 17650] [--hz 60] [--mode airpods|fixed] [--invert-yaw] [--invert-pitch] [--invert-roll] [--debug]")
            exit(0)
        default:
            break
        }
        i += 1
    }
    return cfg
}

@available(macOS 14.0, *)
final class AirPodsUdpBridge: NSObject, CMHeadphoneMotionManagerDelegate {
    private let config: Config
    private let manager = CMHeadphoneMotionManager()
    private let queue: OperationQueue = {
        let q = OperationQueue()
        q.maxConcurrentOperationCount = 1
        q.qualityOfService = .userInteractive
        return q
    }()
    private let sock: Int32
    private var destAddr = sockaddr_in()
    private var seq: UInt32 = 0
    private var referenceAttitude: CMAttitude?
    private var lastSendTime: Double = 0
    private var lastDebugTime: Double = 0
    private var pendingFlags: UInt32 = 0
    private var signalSources: [DispatchSourceSignal] = []

    init(config: Config) {
        self.config = config
        self.pendingFlags = config.modeFlag
        self.sock = socket(AF_INET, SOCK_DGRAM, 0)
        super.init()
        guard self.sock >= 0 else {
            fputs("failed to create UDP socket\n", stderr)
            exit(1)
        }
        self.destAddr.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        self.destAddr.sin_family = sa_family_t(AF_INET)
        self.destAddr.sin_port = config.port.bigEndian
        let ok = config.host.withCString { inet_pton(AF_INET, $0, &self.destAddr.sin_addr) }
        guard ok == 1 else {
            fputs("invalid host: \(config.host)\n", stderr)
            exit(1)
        }
        self.manager.delegate = self
    }

    func start() {
        guard manager.isDeviceMotionAvailable else {
            fputs("CMHeadphoneMotionManager is not available on this Mac\n", stderr)
            exit(1)
        }
        setupSignals()
        setupTerminalInput()
        print("airpods-joc-udp -> \(config.host):\(config.port) (\(Int(config.hz))Hz)")
        print("waiting for AirPods connection...")

        manager.startDeviceMotionUpdates(to: queue) { [weak self] motion, error in
            guard let self else { return }
            if let error {
                fputs("motion error: \(error.localizedDescription)\n", stderr)
                return
            }
            guard let motion else { return }
            self.handleMotion(motion)
        }
    }

    func recenter() {
        queue.addOperation { [weak self] in
            guard let self else { return }
            self.referenceAttitude = nil
            self.pendingFlags |= (1 << 5)
            print("recentered")
        }
    }

    func stop() {
        manager.stopDeviceMotionUpdates()
        close(sock)
    }

    func headphoneMotionManagerDidConnect(_ manager: CMHeadphoneMotionManager) {
        queue.addOperation { [weak self] in
            guard let self else { return }
            self.referenceAttitude = nil
            self.pendingFlags |= self.config.modeFlag | (1 << 5)
            print("AirPods connected")
        }
    }

    func headphoneMotionManagerDidDisconnect(_ manager: CMHeadphoneMotionManager) {
        queue.addOperation { [weak self] in
            guard let self else { return }
            self.referenceAttitude = nil
            print("AirPods disconnected")
        }
    }

    private func handleMotion(_ motion: CMDeviceMotion) {
        let now = CFAbsoluteTimeGetCurrent()
        let minInterval = 1.0 / config.hz
        if now - lastSendTime < minInterval && pendingFlags == 0 {
            return
        }
        lastSendTime = now

        guard let att = motion.attitude.copy() as? CMAttitude else { return }
        if referenceAttitude == nil {
            referenceAttitude = att.copy() as? CMAttitude
        }
        if let ref = referenceAttitude {
            att.multiply(byInverseOf: ref)
        }

        var yaw = att.yaw
        var pitch = att.pitch
        var roll = att.roll

        if config.invertYaw { yaw = -yaw }
        if config.invertPitch { pitch = -pitch }
        if config.invertRoll { roll = -roll }

        pitch = min(max(pitch, -1.45), 1.45)
        roll = min(max(roll, -Double.pi), Double.pi)

        let flags = pendingFlags
        pendingFlags = 0
        sendPacket(yaw: Float(yaw), pitch: Float(pitch), roll: Float(roll), flags: flags)

        if config.debug && now - lastDebugTime >= 0.2 {
            lastDebugTime = now
            let yd = yaw * 180.0 / Double.pi
            let pd = pitch * 180.0 / Double.pi
            let rd = roll * 180.0 / Double.pi
            print(String(format: "yaw=%+6.1f°  pitch=%+6.1f°  roll=%+6.1f°", yd, pd, rd))
        }
    }

    private func sendPacket(yaw: Float, pitch: Float, roll: Float, flags: UInt32) {
        seq = seq &+ 1
        var data = Data()
        data.reserveCapacity(116)

        func putU32(_ v: UInt32) {
            var le = v.littleEndian
            withUnsafeBytes(of: &le) { data.append(contentsOf: $0) }
        }
        func putF32(_ v: Float) {
            var le = v.bitPattern.littleEndian
            withUnsafeBytes(of: &le) { data.append(contentsOf: $0) }
        }

        putU32(0x43434F4A)
        putU32(1)
        putU32(flags)
        putU32(seq)
        putF32(yaw)
        putF32(pitch)
        putF32(roll)
        putF32(0.0)
        putF32(0.0)
        putF32(0.0)
        putF32(0.0)
        putF32(1.0)
        putF32(0.0)
        for _ in 0..<16 {
            putF32(1.0)
        }

        var addr = destAddr
        _ = data.withUnsafeBytes { rawBuf in
            withUnsafePointer(to: &addr) { addrPtr in
                addrPtr.withMemoryRebound(to: sockaddr.self, capacity: 1) { sockPtr in
                    sendto(
                        sock,
                        rawBuf.baseAddress,
                        rawBuf.count,
                        0,
                        sockPtr,
                        socklen_t(MemoryLayout<sockaddr_in>.size)
                    )
                }
            }
        }
    }

    private func setupSignals() {
        signal(SIGINT, SIG_IGN)
        signal(SIGTERM, SIG_IGN)
        signal(SIGUSR1, SIG_IGN)

        for sig in [SIGINT, SIGTERM] {
            let src = DispatchSource.makeSignalSource(signal: sig, queue: .main)
            src.setEventHandler { [weak self] in
                self?.stop()
                exit(0)
            }
            src.resume()
            signalSources.append(src)
        }

        let usr1 = DispatchSource.makeSignalSource(signal: SIGUSR1, queue: .main)
        usr1.setEventHandler { [weak self] in
            self?.recenter()
        }
        usr1.resume()
        signalSources.append(usr1)
    }

    private func setupTerminalInput() {
        guard isatty(STDIN_FILENO) != 0 else { return }
        DispatchQueue.global(qos: .utility).async { [weak self] in
            while let line = readLine() {
                let cmd = line.trimmingCharacters(in: .whitespacesAndNewlines).lowercased()
                if cmd == "r" || cmd == "reset" {
                    self?.recenter()
                } else if cmd == "q" || cmd == "quit" {
                    self?.stop()
                    exit(0)
                }
            }
        }
    }
}

setbuf(stdout, nil)
let cfg = parseArgs()

if #available(macOS 14.0, *) {
    let bridge = AirPodsUdpBridge(config: cfg)
    bridge.start()
    RunLoop.main.run()
} else {
    fputs("macOS 14.0 or later is required\n", stderr)
    exit(1)
}