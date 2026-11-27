pub type Vector = [f64; 3];
pub type Matrix = [[f64; 3]; 3];
pub const IDENTITY: Matrix = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

pub fn multiply(a: Matrix, b: Matrix) -> Matrix {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    out
}
pub fn apply(r: Matrix, p: Vector) -> Vector {
    r.map(|row| row.iter().zip(p).map(|(a, b)| a * b).sum())
}
pub fn rz(angle: f64) -> Matrix {
    let (s, c) = angle.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}
// URDF 的固定轴 RPY：Rz(yaw) · Ry(pitch) · Rx(roll)。
pub fn rpy(angles: Vector) -> Matrix {
    let (sr, cr) = angles[0].sin_cos();
    let (sp, cp) = angles[1].sin_cos();
    multiply(
        rz(angles[2]),
        multiply(
            [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]],
            [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]],
        ),
    )
}
