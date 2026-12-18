use libm::{sqrtf, atan2f, asinf};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quaternion {
    pub w: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Quaternion {
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    pub fn normalize(&mut self) {
        let norm = sqrtf(
            self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z,
        );
        if norm > 0.0 {
            let inv = 1.0 / norm;
            self.w *= inv;
            self.x *= inv;
            self.y *= inv;
            self.z *= inv;
        } else {
            *self = Self::IDENTITY;
        }
    }

    pub fn to_euler_degrees(&self) -> (f32, f32, f32) {
        let rad_to_deg = 180.0 / core::f32::consts::PI;

        let sinr_cosp = 2.0 * (self.w * self.x + self.y * self.z);
        let cosr_cosp = 1.0 - 2.0 * (self.x * self.x + self.y * self.y);
        let roll = atan2f(sinr_cosp, cosr_cosp);

        let sinp = 2.0 * (self.w * self.y - self.z * self.x);
        let pitch = if sinp.abs() >= 1.0 {
            if sinp > 0.0 {
                core::f32::consts::FRAC_PI_2
            } else {
                -core::f32::consts::FRAC_PI_2
            }
        } else {
            asinf(sinp)
        };

        let siny_cosp = 2.0 * (self.w * self.z + self.x * self.y);
        let cosy_cosp = 1.0 - 2.0 * (self.y * self.y + self.z * self.z);
        let yaw = atan2f(siny_cosp, cosy_cosp);

        (roll * rad_to_deg, pitch * rad_to_deg, yaw * rad_to_deg)
    }
}

/// 6-axis Madgwick filter.
pub struct Madgwick {
    q: Quaternion,
    beta: f32,
}

impl Madgwick {
    pub fn new(beta: f32) -> Self {
        Self {
            q: Quaternion::IDENTITY,
            beta,
        }
    }

    pub fn quaternion(&self) -> Quaternion {
        self.q
    }

    pub fn update(
        &mut self,
        gx: f32,
        gy: f32,
        gz: f32,
        ax: f32,
        ay: f32,
        az: f32,
        dt: f32,
    ) {
        let a_norm = sqrtf(ax * ax + ay * ay + az * az);
        if a_norm == 0.0 {
            self.integrate_gyro(gx, gy, gz, dt);
            return;
        }
        let ax = ax / a_norm;
        let ay = ay / a_norm;
        let az = az / a_norm;

        let q = &self.q;

        let f1 = 2.0 * (q.x * q.z - q.w * q.y) - ax;
        let f2 = 2.0 * (q.w * q.x + q.y * q.z) - ay;
        let f3 = 2.0 * (0.5 - q.x * q.x - q.y * q.y) - az;

        let j11 = -2.0 * q.y;
        let j12 = 2.0 * q.z;
        let j13 = -2.0 * q.w;
        let j14 = 2.0 * q.x;
        let j21 = 2.0 * q.x;
        let j22 = 2.0 * q.w;
        let j23 = 2.0 * q.z;
        let j24 = 2.0 * q.y;
        let j31 = 0.0;
        let j32 = -4.0 * q.x;
        let j33 = -4.0 * q.y;
        let j34 = 0.0;

        let mut grad_w = j11 * f1 + j21 * f2 + j31 * f3;
        let mut grad_x = j12 * f1 + j22 * f2 + j32 * f3;
        let mut grad_y = j13 * f1 + j23 * f2 + j33 * f3;
        let mut grad_z = j14 * f1 + j24 * f2 + j34 * f3;

        let g_norm = sqrtf(
            grad_w * grad_w + grad_x * grad_x + grad_y * grad_y + grad_z * grad_z,
        );
        if g_norm > 0.0 {
            let inv = 1.0 / g_norm;
            grad_w *= inv;
            grad_x *= inv;
            grad_y *= inv;
            grad_z *= inv;
        }

        let qdot_w = 0.5 * (-q.x * gx - q.y * gy - q.z * gz);
        let qdot_x = 0.5 * (q.w * gx + q.y * gz - q.z * gy);
        let qdot_y = 0.5 * (q.w * gy - q.x * gz + q.z * gx);
        let qdot_z = 0.5 * (q.w * gz + q.x * gy - q.y * gx);

        let qdot_w = qdot_w - self.beta * grad_w;
        let qdot_x = qdot_x - self.beta * grad_x;
        let qdot_y = qdot_y - self.beta * grad_y;
        let qdot_z = qdot_z - self.beta * grad_z;

        self.q.w += qdot_w * dt;
        self.q.x += qdot_x * dt;
        self.q.y += qdot_y * dt;
        self.q.z += qdot_z * dt;

        self.q.normalize();
    }

    fn integrate_gyro(&mut self, gx: f32, gy: f32, gz: f32, dt: f32) {
        let q = &self.q;

        let qdot_w = 0.5 * (-q.x * gx - q.y * gy - q.z * gz);
        let qdot_x = 0.5 * (q.w * gx + q.y * gz - q.z * gy);
        let qdot_y = 0.5 * (q.w * gy - q.x * gz + q.z * gx);
        let qdot_z = 0.5 * (q.w * gz + q.x * gy - q.y * gx);

        self.q.w += qdot_w * dt;
        self.q.x += qdot_x * dt;
        self.q.y += qdot_y * dt;
        self.q.z += qdot_z * dt;

        self.q.normalize();
    }
}
