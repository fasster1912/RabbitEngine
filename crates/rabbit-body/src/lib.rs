//! A reusable, quasi-static load-hold service. A renderer consumes snapshots,
//! not solver objects. See README for the distinction between input pose, solved
//! isometric muscle state and the mapped (not anatomically calibrated) skin.
mod anatomy_profile;
mod articulated_drive;
pub use articulated_drive::*;
mod attachments;
pub use attachments::*;
mod barbell_squat;
mod body_types;
mod c2_gait;
mod calibrated_gait;
mod contact_load;
pub mod elastic_band;
mod full_body;
mod gait_holdout;
mod gait_validation;
mod math;
mod muscle;
mod skin_correctives;
mod surface;
pub mod surface_grab;
mod tissue;
mod tissue_solver;
pub use anatomy_profile::{
    AnatomyError, AnatomyProfile, SegmentDescriptor, ZoneDescriptor, ANATOMY_COORDINATES,
    ANATOMY_SCHEMA_VERSION, ANATOMY_UNITS, IDENTITY_BASIS, NUM_SEGMENTS, NUM_TISSUE_ZONES,
    SEGMENT_PAIRS,
};
pub use barbell_squat::{
    sample_barbell_squat, solve_two_bone_ik, BarbellSquatMetrics, BarbellSquatSample, SquatIkError,
    TwoBoneIkSolution, BARBELL_MASS_KG, BARBELL_RADIUS_M, BARBELL_SQUAT_PERIOD_S,
};
pub use c2_gait::*;
pub use contact_load::{
    reference_couplings, validate_couplings, ContactError, NetworkMetrics, TissueCoupling,
    ZoneContactMetrics, ZoneIndenter, ZoneLoad, ZonePressure, ZoneTraction, MAX_COUPLINGS,
};
pub use full_body::{
    BodyDynamics, BodyEquipment, BodyMetrics, BodyMotion, BodyPart, BodyPoseSource, BodyProfile,
    BodyRegion, BodyRig, Joint, TissueMetrics, TissueParameters, TissueZone, JOINTS, JOINT_PARENTS,
    NUM_JOINTS, TISSUE_ZONES,
};
pub use gait_holdout::*;
pub use gait_validation::*;
pub use muscle::MuscleState;
use muscle::{EXTENSOR, FLEXOR};
use rabbit_contracts::{SurfaceFrame, SurfaceSource, SurfaceTopology};
pub use skin_correctives::{
    joint_bend_correctives, measure_edge_strain, EdgeStrain, JointBendCorrective,
    SkinCorrectiveError, BEND_CORRECTIVE_JOINTS,
};
use std::{f64::consts::FRAC_PI_2, fmt};
pub use tissue_solver::{
    ConstraintProjectionMetrics, LocalTissueState, Orientation, PoseDriver, ProjectionMetrics,
    TissueError, TissueInput, TissueSolver, ZoneKinematics, ZoneProjectionMetrics,
    EARTH_GRAVITY_M_S2, TISSUE_FIXED_STEP_S,
};
pub const UPPER_M: f64 = 0.30;
pub const LOWER_M: f64 = 0.27;
pub const MAX_ANGLE_RAD: f64 = std::f64::consts::PI * 0.75;
const G: f64 = 9.80665;
const FOREARM_HAND_MASS: f64 = 1.65;
const FOREARM_HAND_COM: f64 = 0.145;
const LOAD_ARM: f64 = 0.30;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Detail {
    Close,
    Far,
}
#[derive(Clone, Copy, Default, Debug)]
pub struct ArmMetrics {
    pub elbow_angle_rad: f64,
    pub hand_load_kg: f64,
    pub required_torque_nm: f64,
    pub supplied_torque_nm: f64,
    pub residual_torque_nm: f64,
    pub flexor: MuscleState,
    pub extensor: MuscleState,
    pub skin_pressure_pa: f64,
    pub skin_indentation_m: f64,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyError {
    TimeStep,
    ElbowAngle,
    HandLoad,
    SkinPressure,
    BodyProfile,
    BaseAcceleration,
    TissueParameters,
    AnatomyProfile,
    TissueDriver,
    ZoneLoad,
    GaitFrequency,
    GaitReference,
    SquatIk,
}
impl fmt::Display for BodyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::TimeStep => "dt must be finite and in (0, 0.25] seconds",
            Self::GaitFrequency => "walk frequency must be finite and in [0.5, 1.8] cycles/s",
            Self::GaitReference => "embedded gait calibration aggregate has invalid schema",
            Self::SquatIk => "barbell squat trajectory or two-bone IK is unreachable for this rig",
            Self::ElbowAngle => "elbow flexion must be finite and in [0,135] degrees",
            Self::SkinPressure => "skin pressure must be finite and in [0,12000] Pa",
            Self::AnatomyProfile => {
                "invalid anatomy profile (validate the versioned descriptor for details)"
            }
            Self::ZoneLoad => "invalid bounded zone contact load or coupling graph",
            Self::TissueDriver => "invalid tissue driver input",
            Self::TissueParameters => {
                "invalid tissue frequency, damping, mass, displacement or support sensitivity"
            }
            Self::BaseAcceleration => {
                "external base acceleration must be finite and have norm <= 60 m/s^2"
            }
            Self::BodyProfile => "body height must be 1.45..2.0 m and mass 45..120 kg, finite",
            Self::HandLoad => "hand load must be finite and in [0,20] kilograms",
        })
    }
}
impl std::error::Error for BodyError {}

pub struct ArmRig {
    skin: surface::Skin,
    patch: tissue::Patch,
    state: ArmMetrics,
    time: f64,
}
impl Default for ArmRig {
    fn default() -> Self {
        Self::new(Detail::Close)
    }
}
impl ArmRig {
    pub fn new(detail: Detail) -> Self {
        let mut rig = Self {
            skin: surface::Skin::new(detail),
            patch: tissue::Patch::default(),
            state: ArmMetrics::default(),
            time: 0.,
        };
        rig.evolve(0., FRAC_PI_2, 0.);
        rig
    }
    /// Apply positive pressure to a material-fixed forearm patch facing +Z.
    /// Changes the command only; displacement responds over subsequent time steps.
    pub fn set_skin_pressure_pa(&mut self, pressure_pa: f64) -> Result<(), BodyError> {
        if !(0. ..=12_000.).contains(&pressure_pa) {
            return Err(BodyError::SkinPressure);
        }
        self.patch.pressure_pa = pressure_pa;
        Ok(())
    }
    /// Pose is prescribed; muscles estimate the effort required to hold it,
    /// not the inertial torque of accelerating the wrist between two snapshots.
    /// On invalid input neither clock, activation nor surface changes.
    pub fn advance(
        &mut self,
        dt_seconds: f64,
        elbow_angle_rad: f64,
        hand_load_kg: f64,
    ) -> Result<(), BodyError> {
        if !dt_seconds.is_finite() || !(dt_seconds > 0. && dt_seconds <= 0.25) {
            return Err(BodyError::TimeStep);
        }
        if !(0. ..=MAX_ANGLE_RAD).contains(&elbow_angle_rad) {
            return Err(BodyError::ElbowAngle);
        }
        if !(0. ..=20.).contains(&hand_load_kg) {
            return Err(BodyError::HandLoad);
        }
        self.evolve(dt_seconds, elbow_angle_rad, hand_load_kg);
        Ok(())
    }
    fn evolve(&mut self, dt: f64, angle: f64, load: f64) {
        let required = G * (FOREARM_HAND_MASS * FOREARM_HAND_COM + load * LOAD_ARM) * angle.sin();
        // Modest prescribed stabilising co-contraction; no claim of EMG calibration.
        let ext_force = (5. + 0.6 * required) * angle.sin();
        let flex_force = (required - EXTENSOR.moment_arm * ext_force) / FLEXOR.moment_arm;
        let flexor = FLEXOR.tick(self.state.flexor.activation, flex_force, angle, dt);
        let extensor = EXTENSOR.tick(self.state.extensor.activation, ext_force, angle, dt);
        let supplied = FLEXOR.moment_arm * flexor.force_n + EXTENSOR.moment_arm * extensor.force_n;
        self.patch.advance(dt);
        self.state = ArmMetrics {
            elbow_angle_rad: angle,
            hand_load_kg: load,
            required_torque_nm: required,
            supplied_torque_nm: supplied,
            residual_torque_nm: required - supplied,
            skin_indentation_m: self.patch.depth_m,
            skin_pressure_pa: self.patch.pressure_pa,
            flexor,
            extensor,
        };
        self.time += dt;
        self.skin.update(angle, self.state, self.time);
    }
    pub fn metrics(&self) -> ArmMetrics {
        self.state
    }
    pub fn wrist_center_m(&self) -> [f64; 3] {
        let angle = self.state.elbow_angle_rad;
        [LOWER_M * angle.sin(), -UPPER_M - LOWER_M * angle.cos(), 0.]
    }
}
impl SurfaceSource for ArmRig {
    fn topology(&self) -> &SurfaceTopology {
        &self.skin.topology
    }
    fn frame(&self) -> &SurfaceFrame {
        &self.skin.frame
    }
}

pub mod probe_contact;
