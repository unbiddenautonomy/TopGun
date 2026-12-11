import Foundation

/// Defaults are the numbers of 4.7. HFOV and VFOV are placeholders until Gate 3 measures them. They are the 1x field:
/// observations at 2x zoom are converted to full-field coordinates first (I-25), which is the same as using the
/// zoomed pair of `fov(zoom:)` on view coordinates.
public struct PlannerConfig: Equatable, Sendable {
    public var hfovDeg = 62.0, vfovDeg = 48.0
    public var yawKp = 1.5, yawKi = 0.8, yawIntegralClamp = 20.0, yawDeadbandDeg = 1.5, yawClampDps = 40.0, yawSlewDps2 = 120.0
    public var thrKp = 2.0, thrKd = 1.3, thrDeadband = 0.04, thrClamp = 0.5, thrSlewPerS = 2.0
    public var pitchKp = 6.0, pitchKd = 18.0, pitchDeadband = 0.05, pitchClampDeg = 6.0, tiltSlewDps = 30.0
    public var errorCutoffHz = 3.0, dEyCutoffHz = 2.0, dEsCutoffHz = 1.0, omegaCutoffHz = 1.0, pitchLagS = 0.15
    public var omegaStarDps = 12.0             // range 5...20
    public var thetaOrbitDeg = 4.0             // range 2...6
    public var orbitGain = 0.5, orbitFadeStart = 0.10, orbitFadeWidth = 0.15
    public var hStarPersonMin = 0.15, hStarPersonMax = 0.55, hStarAbsMin = 0.08, hStarRateLnPerS = 0.25, framePersonH = 0.35
    public var tooCloseH = 0.62, tooCloseReleaseH = 0.55, tooCloseEdge = 0.02, tooClosePitchDeg = 3.0
    public var cyStarDefault = 0.50, cyStarMin = 0.35, cyStarMax = 0.65, cyStarStep = 0.05, cyStarRatePerS = 0.05
    public var lostConfidence = 0.3, maxFrameAgeMs = 250.0
    public var relocateToleranceDeg = 3.0, relocateMismatchDeg = 20.0, orbitMaxDeg = 720.0, orbitMaxS = 90.0
    public var rttHalfGainMs = 120.0
    public init() {}

    public static let relocateAngles: [Double] = [15, 30, 45, 90, 180]

    /// The field of view at a camera zoom (I-25): about 33.4 x 25.1 degrees at 2x with the placeholder 62 x 48.
    public func fov(zoom: Double) -> (hDeg: Double, vDeg: Double) {
        (ZoomGeometry.fov(hfovDeg, zoom: zoom), ZoomGeometry.fov(vfovDeg, zoom: zoom))
    }
}

public enum AssistRequest: Equatable, Sendable {
    case follow                                 // also ends a running Relocate or Orbit
    case zoom(hStar: Double)                    // absolute. Frame Person sends 0.35.
    case zoomStep(lnUnits: Double)              // relative. The HUD buttons send +0.2 (closer) and -0.2 (wider).
    case relocate(dir: Int, angleDeg: Double)   // dir +1 or -1. Angle 15, 30, 45, 90, or 180.
    case orbit(dir: Int)
    case nudgeCyStar(steps: Int)                // +1 or -1 from POINT_UP and POINT_DOWN
}

public enum MoveEnd: Equatable, Sendable { case relocateDone, relocateTimeout, yawMismatch, orbitLimit, replaced }

public struct PlannerDebug: Equatable, Sendable {
    public var ex: Double, betaDeg: Double, ey: Double, es: Double, dEy: Double, dEs: Double
    public var thetaUsedDeg: Double, omegaMeasDps: Double, yawIntegral: Double, dt: Double
    public init(ex: Double = 0, betaDeg: Double = 0, ey: Double = 0, es: Double = 0, dEy: Double = 0, dEs: Double = 0,
                thetaUsedDeg: Double = 0, omegaMeasDps: Double = 0, yawIntegral: Double = 0, dt: Double = 0) {
        self.ex = ex; self.betaDeg = betaDeg; self.ey = ey; self.es = es; self.dEy = dEy; self.dEs = dEs
        self.thetaUsedDeg = thetaUsedDeg; self.omegaMeasDps = omegaMeasDps; self.yawIntegral = yawIntegral; self.dt = dt
    }
}

public struct PlannerInputs: Sendable {
    public var observation: TrackObservation
    public var hasAttitude25Hz: Bool            // capability ATTITUDE_25HZ
    public var smoothedRttMs: Double?
    public var nowNs: UInt64
    public init(observation: TrackObservation, hasAttitude25Hz: Bool, smoothedRttMs: Double?, nowNs: UInt64) {
        self.observation = observation; self.hasAttitude25Hz = hasAttitude25Hz
        self.smoothedRttMs = smoothedRttMs; self.nowNs = nowNs
    }
}

public struct PlannerOutput: Equatable, Sendable {
    public var intent: ControlIntent            // source assistPlanner, track stamp filled
    public var trackValid: Bool
    public var submode: AssistSubmode
    public var hStar: Double; public var cyStar: Double; public var arcDeg: Double
    public var tooCloseActive: Bool; public var gainsHalved: Bool
    public var moveEnded: MoveEnd?              // set on the one step where a Relocate or Orbit ends
    public var debug: PlannerDebug
}

/// Image-based visual servoing of 4.7: one tracker observation in, one bounded intent out.
public struct AssistPlanner: Sendable {
    private struct Move: Sendable {
        var dir: Double; var angleDeg: Double?; var startNs: UInt64; var yawStartDeg: Double?
    }
    private struct AttitudeSample: Sendable { var droneMs: UInt32; var pitchDeg: Double }

    private var config: PlannerConfig
    private var engaged = false
    private var mode: AssistSubmode = .none
    private var kind: TargetKind = .person
    private var h0 = 0.0
    private var hStar = 0.0, hStarTarget = 0.0
    private var cyStar = 0.5, cyStarTarget = 0.5
    private var arcDeg = 0.0
    private var move: Move?
    private var pendingEnd: MoveEnd?
    private var tooClose = false
    private var yawIntegral = 0.0
    private var lastCaptureMs: UInt32?

    private var lpBeta: LowPass1, lpEy: LowPass1, lpEs: LowPass1
    private var dEyFilter: FilteredDerivative, dEsFilter: FilteredDerivative
    private var omegaFilter: LowPass1
    private var pitchLag: LowPass1
    private var yawSlew: RateLimiter, thrSlew: RateLimiter, pitchSlew: RateLimiter, rollSlew: RateLimiter

    private var attitude: [AttitudeSample] = []
    private var yawUnwrappedDeg: Double?
    private var lastTelemetryYawDeg: Double?

    public init(config: PlannerConfig = PlannerConfig()) {
        self.config = config
        lpBeta = LowPass1(cutoffHz: config.errorCutoffHz)
        lpEy = LowPass1(cutoffHz: config.errorCutoffHz)
        lpEs = LowPass1(cutoffHz: config.errorCutoffHz)
        dEyFilter = FilteredDerivative(cutoffHz: config.dEyCutoffHz)
        dEsFilter = FilteredDerivative(cutoffHz: config.dEsCutoffHz)
        omegaFilter = LowPass1(cutoffHz: config.omegaCutoffHz)
        pitchLag = LowPass1(timeConstantS: config.pitchLagS)
        yawSlew = RateLimiter(ratePerSecond: config.yawSlewDps2)
        thrSlew = RateLimiter(ratePerSecond: config.thrSlewPerS)
        pitchSlew = RateLimiter(ratePerSecond: config.tiltSlewDps)
        rollSlew = RateLimiter(ratePerSecond: config.tiltSlewDps)
    }

    /// The Settings screen's Orbit rate and roll limit, clamped to their ranges. Used from the next step on.
    public mutating func setOrbitSettings(omegaStarDps: Double, thetaOrbitDeg: Double) {
        if omegaStarDps.isFinite { config.omegaStarDps = omegaStarDps.clamped(to: 5...20) }
        if thetaOrbitDeg.isFinite { config.thetaOrbitDeg = thetaOrbitDeg.clamped(to: 2...6) }
    }

    public var orbitSettings: (omegaStarDps: Double, thetaOrbitDeg: Double) { (config.omegaStarDps, config.thetaOrbitDeg) }

    public var isEngaged: Bool { engaged }
    public var submode: AssistSubmode { mode }
    public var isMoveRunning: Bool { mode == .relocate || mode == .orbit }

    // MARK: Telemetry

    /// Keeps 1000 ms of pitch keyed by drone time, and an unwrapped yaw for the Relocate cross-check.
    public mutating func noteTelemetry(_ s: TelemetrySample) {
        attitude.append(AttitudeSample(droneMs: s.droneTimestampMs, pitchDeg: s.pitchDeg))
        let newest = s.droneTimestampMs
        attitude.removeAll { Int32(bitPattern: newest &- $0.droneMs).magnitude > 1000 }
        if let last = lastTelemetryYawDeg, let u = yawUnwrappedDeg {
            yawUnwrappedDeg = u + Self.wrap180(s.yawDeg - last)
        } else {
            yawUnwrappedDeg = s.yawDeg
        }
        lastTelemetryYawDeg = s.yawDeg
    }

    private func pitchNearest(_ captureMs: UInt32) -> Double? {
        var best: (distance: UInt32, pitch: Double)?
        for a in attitude {
            let d = Int32(bitPattern: a.droneMs &- captureMs).magnitude
            if let b = best, b.distance <= d { continue }
            best = (d, a.pitchDeg)
        }
        return best?.pitch
    }

    // MARK: Engagement and requests

    /// h0 and hStar from the box, cyStar 0.50, filters reset, submode follow.
    public mutating func engage(first: TrackObservation, nowNs: UInt64) {
        let attitudeKeep = attitude, yawKeep = yawUnwrappedDeg, lastYawKeep = lastTelemetryYawDeg
        self = AssistPlanner(config: config)
        attitude = attitudeKeep; yawUnwrappedDeg = yawKeep; lastTelemetryYawDeg = lastYawKeep
        engaged = true
        mode = .follow
        kind = first.kind
        h0 = max(0.001, first.fullFieldBox.height)
        hStar = clampHStar(first.fullFieldBox.height)
        hStarTarget = hStar
        cyStar = config.cyStarDefault
        cyStarTarget = cyStar
    }

    public mutating func disengage() {
        let attitudeKeep = attitude, yawKeep = yawUnwrappedDeg, lastYawKeep = lastTelemetryYawDeg
        self = AssistPlanner(config: config)
        attitude = attitudeKeep; yawUnwrappedDeg = yawKeep; lastTelemetryYawDeg = lastYawKeep
    }

    /// The h_star limits of 4.7: 0.15 to 0.55 for a person, otherwise max(0.08, 0.5 h0) to min(0.55, 1.5 h0).
    func hStarLimits() -> ClosedRange<Double> {
        switch kind {
        case .person:
            return config.hStarPersonMin...config.hStarPersonMax
        case .object:
            let lo = max(config.hStarAbsMin, 0.5 * h0)
            let hi = min(config.hStarPersonMax, 1.5 * h0)
            return lo <= hi ? lo...hi : hi...hi
        }
    }

    private func clampHStar(_ h: Double) -> Double {
        guard h.isFinite else { return hStarLimits().lowerBound }
        return h.clamped(to: hStarLimits())
    }

    /// False when refused (table of 6.6).
    public mutating func request(_ r: AssistRequest, nowNs: UInt64) -> Bool {
        guard engaged else { return false }
        switch r {
        case .follow:
            if isMoveRunning { pendingEnd = .replaced }
            endMove()
            hStarTarget = hStar
            mode = .follow
            return true
        case .zoom(let h):
            guard !isMoveRunning, h.isFinite, h > 0 else { return false }
            hStarTarget = clampHStar(h)
            mode = hStarTarget == hStar ? .follow : .zoom
            return true
        case .zoomStep(let ln):
            guard !isMoveRunning, ln.isFinite else { return false }
            hStarTarget = clampHStar(hStarTarget * exp(ln))
            mode = hStarTarget == hStar ? .follow : .zoom
            return true
        case .relocate(let dir, let angle):
            guard !isMoveRunning, dir == 1 || dir == -1, PlannerConfig.relocateAngles.contains(angle) else { return false }
            startMove(dir: dir, angle: angle, nowNs: nowNs)
            mode = .relocate
            return true
        case .orbit(let dir):
            guard !isMoveRunning, dir == 1 || dir == -1 else { return false }
            startMove(dir: dir, angle: nil, nowNs: nowNs)
            mode = .orbit
            return true
        case .nudgeCyStar(let steps):
            cyStarTarget = (cyStarTarget + Double(steps) * config.cyStarStep).clamped(to: config.cyStarMin...config.cyStarMax)
            return true
        }
    }

    private mutating func startMove(dir: Int, angle: Double?, nowNs: UInt64) {
        hStarTarget = hStar                    // a zoom in progress stops where it is
        move = Move(dir: Double(dir), angleDeg: angle, startNs: nowNs, yawStartDeg: yawUnwrappedDeg)
        arcDeg = 0
        yawIntegral = 0
    }

    private mutating func endMove() {
        move = nil
        yawIntegral = 0
    }

    // MARK: Step

    public mutating func step(_ inputs: PlannerInputs) -> PlannerOutput {
        let o = inputs.observation
        let c = config

        // 1. dt from capture times, limited to 0.02...0.20 s. The first step uses 0.05 s.
        var dt = 0.05
        if let last = lastCaptureMs {
            dt = (Double(Int32(bitPattern: o.captureTsMs &- last)) / 1000).clamped(to: 0.02...0.20)
        }
        lastCaptureMs = o.captureTsMs

        var debug = PlannerDebug(dt: dt)
        let halved = (inputs.smoothedRttMs ?? 0) > c.rttHalfGainMs
        var ended = pendingEnd
        pendingEnd = nil

        // 2. Validity.
        let valid = engaged && o.confidence >= c.lostConfidence && o.frameAgeMs <= c.maxFrameAgeMs
            && o.box.height > 0 && o.box.width > 0 && o.confidence.isFinite && o.frameAgeMs.isFinite
            && o.zoom.isFinite && o.zoom >= 1 && o.zoom <= 4
        guard valid else {
            // The intent is all zero, so the slew limiters restart from zero when the track returns.
            yawSlew.reset(to: 0); thrSlew.reset(to: 0); pitchSlew.reset(to: 0); rollSlew.reset(to: 0)
            _ = pitchLag.step(0, dt: dt)
            let intent = ControlIntent(source: .assistPlanner,
                                       track: TrackStamp(valid: false, ageAtProductionMs: o.frameAgeMs.isFinite ? o.frameAgeMs : 65534,
                                                         confidence: o.confidence.isFinite ? o.confidence : 0),
                                       assistSubmode: mode, producedAtNs: inputs.nowNs)
            return PlannerOutput(intent: intent, trackValid: false, submode: mode, hStar: hStar, cyStar: cyStar,
                                 arcDeg: arcDeg, tooCloseActive: tooClose, gainsHalved: halved, moveEnded: ended,
                                 debug: debug)
        }

        // 3. Errors, in full-field coordinates (I-25).
        let full = o.fullFieldBox
        let ex = full.cx - 0.5
        let halfH = c.hfovDeg * Double.pi / 360
        let beta = atan(2 * ex * tan(halfH)) * 180 / Double.pi
        let thetaDeg: Double
        if inputs.hasAttitude25Hz, let p = pitchNearest(o.captureTsMs) {
            thetaDeg = p
        } else {
            thetaDeg = pitchLag.value
        }
        let cyc = full.cy - thetaDeg / c.vfovDeg           // theta / VFOV, both in the same unit
        let ey = cyc - cyStar
        let es = log(hStar / full.height)

        // 4. Filters.
        let fBeta = lpBeta.step(beta, dt: dt)
        let fEy = lpEy.step(ey, dt: dt)
        let fEs = lpEs.step(es, dt: dt)
        let dEy = dEyFilter.step(fEy, dt: dt)
        let dEs = dEsFilter.step(fEs, dt: dt)

        // 5. References.
        let lnStep = c.hStarRateLnPerS * dt
        let lnNow = log(hStar), lnTarget = log(hStarTarget)
        hStar = exp(lnNow + min(max(lnTarget - lnNow, -lnStep), lnStep)).clamped(to: hStarLimits())
        if abs(log(hStar) - lnTarget) < 1e-9 { hStar = hStarTarget }
        if mode == .zoom && hStar == hStarTarget { mode = .follow }
        let cyStep = c.cyStarRatePerS * dt
        cyStar = (cyStar + min(max(cyStarTarget - cyStar, -cyStep), cyStep)).clamped(to: c.cyStarMin...c.cyStarMax)

        // 6. Gains.
        let k = halved ? 0.5 : 1.0

        // 7. Laws.
        let moving = isMoveRunning
        if moving {
            yawIntegral = (yawIntegral + k * c.yawKi * fBeta * dt).clamped(to: -c.yawIntegralClamp...c.yawIntegralClamp)
        } else {
            yawIntegral = 0
        }
        var yaw = (k * c.yawKp * deadband(fBeta, c.yawDeadbandDeg) + yawIntegral).clamped(to: -c.yawClampDps...c.yawClampDps)
        let thr = (-(k * c.thrKp * deadband(fEy, c.thrDeadband) + k * c.thrKd * dEy)).clamped(to: -c.thrClamp...c.thrClamp)
        var pitch = (-(k * c.pitchKp * deadband(fEs, c.pitchDeadband) + k * c.pitchKd * dEs))
            .clamped(to: -c.pitchClampDeg...c.pitchClampDeg)

        // 8. Too-close guard. Height in the full field; the edge margin in the view, where a box is cut off (I-25).
        if full.height >= c.tooCloseH || o.box.edgeMargin < c.tooCloseEdge {
            tooClose = true
        } else if tooClose && full.height < c.tooCloseReleaseH {
            tooClose = false
        }
        if tooClose { pitch = c.tooClosePitchDeg }

        // 9. Orbit law. omega_meas and the arc use the yaw rate that was in effect over the last dt.
        let previousYaw = yawSlew.value
        let omegaMeas = abs(omegaFilter.step(previousYaw, dt: dt))
        var roll = 0.0
        if moving, let m = move {
            let g = (1 - (abs(ex) - c.orbitFadeStart) / c.orbitFadeWidth).clamped(to: 0...1)
            roll = m.dir * (c.orbitGain * (c.omegaStarDps - omegaMeas)).clamped(to: 0...c.thetaOrbitDeg) * g
            arcDeg += -m.dir * previousYaw * dt
        }

        // 10. Move end.
        if moving, let m = move {
            let elapsedS = elapsedMs(m.startNs, inputs.nowNs) / 1000
            var end: MoveEnd?
            if let angle = m.angleDeg {
                if arcDeg >= angle - c.relocateToleranceDeg {
                    end = .relocateDone
                } else if elapsedS > angle / 6 + 5 {
                    end = .relocateTimeout
                } else if let y0 = m.yawStartDeg, let y = yawUnwrappedDeg,
                          abs(arcDeg - (-m.dir * (y - y0))) > c.relocateMismatchDeg {
                    end = .yawMismatch
                }
            } else if abs(arcDeg) >= c.orbitMaxDeg || elapsedS > c.orbitMaxS {
                end = .orbitLimit
            }
            if let end {
                ended = end
                endMove()
                mode = .follow
                roll = 0
                yaw = (k * c.yawKp * deadband(fBeta, c.yawDeadbandDeg)).clamped(to: -c.yawClampDps...c.yawClampDps)
            }
        }

        // 11. Slew limits, then the intent.
        let yawOut = yawSlew.step(toward: yaw, dt: dt)
        let thrOut = thrSlew.step(toward: thr, dt: dt)
        let pitchOut = pitchSlew.step(toward: pitch, dt: dt)
        let rollOut = rollSlew.step(toward: roll, dt: dt)
        _ = pitchLag.step(pitchOut, dt: dt)

        debug = PlannerDebug(ex: ex, betaDeg: beta, ey: ey, es: es, dEy: dEy, dEs: dEs, thetaUsedDeg: thetaDeg,
                             omegaMeasDps: omegaMeas, yawIntegral: yawIntegral, dt: dt)
        let intent = ControlIntent(rollDeg: rollOut, pitchDeg: pitchOut, yawRateDps: yawOut, throttle: thrOut,
                                   source: .assistPlanner,
                                   track: TrackStamp(valid: true, ageAtProductionMs: o.frameAgeMs, confidence: o.confidence),
                                   assistSubmode: mode, producedAtNs: inputs.nowNs)
        return PlannerOutput(intent: intent, trackValid: true, submode: mode, hStar: hStar, cyStar: cyStar, arcDeg: arcDeg,
                             tooCloseActive: tooClose, gainsHalved: halved, moveEnded: ended, debug: debug)
    }

    static func wrap180(_ deg: Double) -> Double {
        var d = deg.truncatingRemainder(dividingBy: 360)
        if d > 180 { d -= 360 } else if d < -180 { d += 360 }
        return d
    }
}
