// Drone detect-and-avoid: SysML v2 system model (textual notation), iteration 2.
// Requirements -> architecture -> behaviour -> analysis -> verification.
// Values match config.py; the Monte Carlo results that verify them are in results/verification.md.

package DroneDetectAndAvoid {
    private import ScalarValues::*;
    private import ISQ::*;
    private import SI::*;

    // ==================================================================================
    // 1. Requirements
    // ==================================================================================
    requirement def <'REQ-SEP-01'> MinimumSeparation {
        doc /* The UAV shall keep at least 20 m from an intruding drone in at least 99 % of
             * conflict encounters with intruders flying at up to 30 m/s that approach from
             * inside the field of regard (REQ-FOR-01). */
        subject uav : DroneSystem;
        attribute minSeparation : LengthValue = 20 [m];
        attribute requiredSuccessRate : Real = 0.99;
        attribute maxIntruderSpeed : SpeedValue = 30 [m/s];
        attribute achievedSuccessRate : Real;
        require constraint { achievedSuccessRate >= requiredSuccessRate }
    }

    requirement def <'REQ-FA-01'> FalseAlertRate {
        doc /* The UAV shall manoeuvre in at most 5 % of encounters with intruders that would
             * have passed at least 60 m away without any action. */
        subject uav : DroneSystem;
        attribute harmlessMissDistance : LengthValue = 60 [m];
        attribute maxFalseAlertRate : Real = 0.05;
        attribute achievedFalseAlertRate : Real;
        require constraint { achievedFalseAlertRate <= maxFalseAlertRate }
    }

    requirement def <'REQ-LAT-01'> ResponseLatency {
        doc /* The time from a camera frame to the resulting manoeuvre command shall not exceed 0.2 s. */
        subject uav : DroneSystem;
        attribute maxLatency : TimeValue = 0.2 [s];
        attribute achievedLatency : TimeValue;
        require constraint { achievedLatency <= maxLatency }
    }

    requirement def <'REQ-FOR-01'> FieldOfRegard {
        doc /* The sensor shall watch at least 45 degrees either side of the flight path and
             * 20 degrees above and below it. In iteration 1, REQ-SEP-01 referred to "the camera's
             * field of view", which made the requirement depend on the design. This requirement
             * now defines the region to be watched independently of any camera. */
        subject uav : DroneSystem;
        attribute minHalfAzimuthDeg : Real = 45.0;
        attribute minHalfElevationDeg : Real = 20.0;
        require constraint { uav.camera.horizontalFovDeg / 2 >= minHalfAzimuthDeg }
        require constraint { uav.camera.verticalFovDeg / 2 >= minHalfElevationDeg }
    }

    requirement separationRequirement : MinimumSeparation {
        subject uav : DroneSystem;
    }
    requirement falseAlertRequirement : FalseAlertRate {
        subject uav : DroneSystem;
    }
    requirement latencyRequirement : ResponseLatency {
        subject uav : DroneSystem;
    }
    requirement fieldOfRegardRequirement : FieldOfRegard {
        subject uav : DroneSystem;
    }

    requirement droneSpecification {
        doc /* Top-level detect-and-avoid specification for the UAV. */
        subject uav : DroneSystem;
        require separationRequirement;
        require falseAlertRequirement;
        require latencyRequirement;
        require fieldOfRegardRequirement;
    }

    // ==================================================================================
    // 2. Architecture: parts and the data flowing between them
    // ==================================================================================
    item def ImageFrame;
    item def Detection;          // bounding box: where the intruder is in the image and how big
    item def Track;              // estimated intruder position and velocity, with their uncertainty
    item def AvoidanceCommand;   // escape direction and mode for the flight controller

    port def ImagePort { out item frame : ImageFrame; }
    port def DetectionPort { out item detection : Detection; }
    port def TrackPort { out item track : Track; }
    port def CommandPort { out item command : AvoidanceCommand; }

    part def Camera {
        doc /* Selected in the camera trade study (04_camera_trade_study.py): 8K sensor, 100 degree lens. */
        attribute imageWidthPx : Integer = 7680;
        attribute horizontalFovDeg : Real = 100.0;
        attribute verticalFovDeg : Real = 67.7;
        attribute frameRateHz : Real = 30.0;
        port imageOut : ImagePort;
    }
    part def Detector {
        doc /* AI object detector that finds drones in each frame. Its performance values are
             * assumptions until it is calibrated on real drone video. */
        attribute size50PctPx : Real = 6.0;     // apparent width found in 50 % of frames
        port imageIn : ~ImagePort;
        port detectionsOut : DetectionPort;
    }
    part def Tracker {
        doc /* Kalman filter with a constant-velocity model. Confirms a track after 3 detections in
             * 5 frames; drops it after 0.5 s without a detection while the intruder should be in
             * view; keeps predicting it for up to 8 s after it leaves the picture. */
        port detectionsIn : ~DetectionPort;
        port tracksOut : TrackPort;
    }
    part def ThreatAssessment {
        doc /* Predicts the time and distance of closest approach and alerts when the time left is
             * only just enough to move far enough sideways. */
        attribute separationMargin : LengthValue = 5 [m];          // aim for 20 m + 5 m
        attribute assumedMinIntruderSize : LengthValue = 0.35 [m]; // range from size: assume a small drone
        attribute assumedTypicalIntruderSize : LengthValue = 0.5 [m];
        attribute timeMargin : TimeValue = 2 [s];
        attribute maxRelativeTimeError : Real = 0.3;              // judge a track only when its time-to-go is within 30 %
        port tracksIn : ~TrackPort;
        port commandOut : CommandPort;
    }
    part def FlightController {
        attribute maxAcceleration : AccelerationValue = 4 [m/s**2];
        attribute maxSpeed : SpeedValue = 22 [m/s];
        port commandIn : ~CommandPort;
    }

    part def DroneSystem {
        part camera : Camera;
        part detector : Detector;
        part tracker : Tracker;
        part threatAssessment : ThreatAssessment;
        part flightController : FlightController;

        connect camera.imageOut to detector.imageIn;
        connect detector.detectionsOut to tracker.detectionsIn;
        connect tracker.tracksOut to threatAssessment.tracksIn;
        connect threatAssessment.commandOut to flightController.commandIn;

        exhibit state daaMode : DAAMode;
    }

    // ==================================================================================
    // 3. Behaviour: detect-and-avoid modes (implemented in daa/avoidance.py)
    // ==================================================================================
    attribute def TrackConfirmed;
    attribute def TrackLost;
    attribute def ThreatPredicted;
    attribute def ThreatPassed;
    attribute def CruiseRegained;

    state def DAAMode {
        entry; then cruise;

        state cruise;
        state tracking;
        state avoiding;
        state resuming;

        transition cruise_to_tracking first cruise accept TrackConfirmed then tracking;
        transition tracking_to_cruise first tracking accept TrackLost then cruise;
        transition tracking_to_avoiding first tracking accept ThreatPredicted then avoiding;
        transition avoiding_to_resuming first avoiding accept ThreatPassed then resuming;
        transition resuming_to_avoiding first resuming accept ThreatPredicted then avoiding;
        transition resuming_to_cruise first resuming accept CruiseRegained then cruise;
    }

    // ==================================================================================
    // 4. Analysis
    // ==================================================================================
    calc def RequiredDetectionRange {
        doc /* How far away a head-on intruder must be found (see 01_detection_budget.py). */
        in closingSpeed : SpeedValue;
        in confirmTime : TimeValue;
        in latency : TimeValue;
        in manoeuvreTime : TimeValue;
        return : LengthValue = closingSpeed * (confirmTime + latency + manoeuvreTime);
    }

    calc def GuaranteedSeparation {
        doc /* The camera judges range from apparent size, so the smallest drone is closer than it
             * looks. Aiming for 25 m while assuming a 0.35 m drone still gives a 0.3 m drone
             * 25 x 0.3 / 0.35 = 21.4 m, above the required 20 m. */
        in targetSeparation : LengthValue;
        in smallestIntruderSize : LengthValue;
        in assumedMinIntruderSize : LengthValue;
        return : LengthValue = targetSeparation * smallestIntruderSize / assumedMinIntruderSize;
    }

    // ==================================================================================
    // 5. The design and how each requirement is verified
    // ==================================================================================
    part droneDesign : DroneSystem;

    satisfy droneSpecification by droneDesign;

    verification def EncounterMonteCarlo {
        doc /* 9,000 simulated encounters: 3,000 conflicts, 3,000 harmless encounters and 3,000
             * beyond the requirements (02_run_encounters.py). A requirement passes only if the
             * whole 95 % confidence interval meets it (03_verify_requirements.py). */
        subject uav : DroneSystem;
        objective encounterObjective {
            verify separationRequirement;
            verify falseAlertRequirement;
        }
    }

    verification def DesignInspection {
        doc /* Checked against the design values: camera field of view, and the latency assumed in
             * every simulation (to be measured on the real detector). */
        subject uav : DroneSystem;
        objective inspectionObjective {
            verify fieldOfRegardRequirement;
            verify latencyRequirement;
        }
    }

    verification monteCarloRun : EncounterMonteCarlo {
        subject uav :> droneDesign;
    }

    verification designReview : DesignInspection {
        subject uav :> droneDesign;
    }
}
