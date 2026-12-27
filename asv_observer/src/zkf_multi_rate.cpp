#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "asv_interfaces/msg/state_observer.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

/*
===============================================================================
MULTI-RATE ZONOTOPIC KALMAN FILTER (ZKF) FOR ROS 2
Node name: zkf_multi_rate
===============================================================================

PURPOSE
-------
Port the TWO-ZONOTOPE, MULTI-RATE filtering sequence of ZKF_Cybership_A.m
to the ROS 2 topics and operating conventions of ukf_multi_rate_node.cpp.

This is NOT a covariance UKF: uncertainty is represented by a zonotope
                   Z = {c + H*xi : ||xi||_infinity <= 1}
where c is the center and columns of H are bounded-error generators.

MATLAB STATE PARTITION
----------------------
  Rotation:  cr = [psi, r, sigma_r_e, b_gy]^T           (4 states)
  Position:  cp = [x, y, u, v, sigma_u_e, sigma_v_e,
                   b_ax, b_ay]^T                       (8 states)

THE PUBLISHED FULL VECTOR IS UKF-COMPATIBLE:
  [x, y, psi, u, v, r, b_ax, b_ay, b_gy,
   sigma_u_e, sigma_v_e, sigma_r_e]                     (12 states)

SENSOR TIMING
-------------
  ARMING:        MAVROS armed=true -> wait startup_delay_sec before accepting
                 IMU or GPS/compass packets; reset everything on disarm.
  IMU:           /<my_id>/comunication/imu_ext/data       (~100 Hz)
  Navigation:    /<my_id>/observer/data_sensors            (~10 Hz)
  Armed state:   /<my_id>/mavros/state

On each IMU callback:
  1) Snapshot newest navigation packet / zero-order-hold control inputs.
  2) Correct rotational zonotope with [gyro] or [psi, gyro].
  3) Reduce rotational generator count.
  4) Compensate IMU accelerometers and calculate acceleration residuals.
  5) Correct positional zonotope with [ax_res, ay_res] or
     [GPSx, GPSy, ax_res, ay_res].
  6) Reduce positional generator count.
  7) Publish CURRENT corrected posterior and interval bounds.
  8) Predict both zonotopes to PRIOR of next IMU sample.

THE ORDER IS DELIBERATE: correction -> reduction -> output -> prediction.
The navigation packet is consumed ONCE, not replayed on every IMU sample.

SOURCE-VERIFIED GEOMETRY, INTENTIONALLY REPLACED VESSEL MODEL
-------------------------------------------------------------
The interval helpers were cross-checked against the supplied MATLAB files:
  zkf_max_min_trig.m, zkf_rad_mid.m, zkf_aligned_box.m.
The zonotopic update and generator-reduction equations were checked against
ZKF_Cybership_A.m and the legacy Zonotopo.cpp.

The model is deliberately NOT the Cybership invM*tau/Vessel model:
  - control acceleration Gm and modeled acceleration sigma_m are evaluated
    with the same identified Xu/Xv/Xr polynomials as ukf_multi_rate_node.cpp;
  - propulsion region comes from delta_left and delta_right, like the UKF;
  - input commands are held constant between low-rate packets.

The legacy Zonotopo.cpp::reduccionOrden has an indexing issue in its
diagonal residual-generator calculation and its max_min_trig rejects heading
intervals > pi/4. Do NOT copy either behavior: use the supplied MATLAB
generator reduction and wide-interval trig bounding algorithms instead.

This is a source-checked port; numerical ROS 2/rosbag validation is still
required, and the ZKF uncertainty bounds are not UKF covariance matrices.

The observer/data_sensors indices match the supplied UKF:
 [x, y, psi, r_low, delta_diff, delta_mean, beta, delta_left, delta_right]
r_low initializes the state; ongoing gyro measurements come from the IMU.
===============================================================================
*/

class ZkfMultiRate : public rclcpp::Node
{
public:
  ZkfMultiRate() : rclcpp::Node("zkf_multi_rate")
  {
    /*
    ===========================================================================
    1. PARAMETERS
    ===========================================================================
    MATLAB parameter mapping:
      Max_n_r : 2 bounded measurement errors [psi, gyro]
      Max_n_p : 4 bounded measurement errors [x, y, ax, ay]
      Max_w_r : 2 process half-widths [sigma_r_e, b_gy]
      Max_w_p : 4 process half-widths [sigma_u_e, sigma_v_e, b_ax, b_ay]
      q_r : maximum rotational generator columns after correction/reduction
      q_p : maximum positional generator columns after correction/reduction
            Both limits are independently configured in the ROS 2 YAML file.
      Wr / Wp : diagonal generator-importance weights

    IMPORTANT: These are zonotope half-widths (generator magnitudes), NOT
    the UKF's covariance variances. Tune them as bounds, not as UKF Q/R.
    */
    declare_parameter<std::string>("my_id", "ASV1");
    declare_parameter<double>("Ts", 10.0);       // milliseconds, like UKF
    declare_parameter<double>("gravity", 9.81);
    // Wait after the MAVROS armed rising edge before accepting ANY sensor
    // measurements. 0.7 s approximates seven skipped 10-Hz nav packets in
    // observer_zono.cpp; tune this in YAML for the actual vehicle.
    declare_parameter<double>("startup_delay_sec", 0.7);
    declare_parameter<std::vector<double>>("Xu", std::vector<double>(6, 0.0));
    declare_parameter<std::vector<double>>("Xv", std::vector<double>(12, 0.0));
    declare_parameter<std::vector<double>>("Xr", std::vector<double>(12, 0.0));

    declare_parameter<std::vector<double>>("Max_n_r", {0.05, 0.14});
    declare_parameter<std::vector<double>>("Max_n_p", {0.45, 0.45, 0.14, 0.11});
    declare_parameter<std::vector<double>>("Max_w_r", {0.03, 0.001});
    declare_parameter<std::vector<double>>("Max_w_p", {0.09, 0.09, 0.005, 0.005});
    // INDEPENDENT generator limits (not linked by q_p = 2*q_r).
    // These are maximum numbers of generator COLUMNS after reduction.
    // The positional limit must be >= 8; the rotational limit >= 4.
    declare_parameter<int>("q_r", 300);
    declare_parameter<int>("q_p", 600);
    declare_parameter<std::vector<double>>("Wr", std::vector<double>(4, 1.0));
    declare_parameter<std::vector<double>>("Wp", std::vector<double>(8, 1.0));

    // Initial center uses first navigation packet. These are the initial
    // half-widths (diag(Hr), diag(Hp)); MATLAB initializes both to identity.
    declare_parameter<std::vector<double>>("initial_halfwidth_r",
                                           std::vector<double>(4, 1.0));
    declare_parameter<std::vector<double>>("initial_halfwidth_p",
                                           std::vector<double>(8, 1.0));

    // Optional extra diagnostics; can be switched on for offline comparison.
    declare_parameter<bool>("publish_diagnostics", true);

    /*
    ===========================================================================
    2. READ & VALIDATE PARAMETERS
    ===========================================================================
    */
    my_id_ = get_parameter("my_id").as_string();
    ts_ms_ = get_parameter("Ts").as_double();
    gravity_ = get_parameter("gravity").as_double();
    startup_delay_sec_ = get_parameter("startup_delay_sec").as_double();
    dt_ = ts_ms_ / 1000.0;

    xu_ = get_parameter("Xu").as_double_array();
    xv_ = get_parameter("Xv").as_double_array();
    xr_ = get_parameter("Xr").as_double_array();

    nr_ = get_parameter("Max_n_r").as_double_array();
    np_ = get_parameter("Max_n_p").as_double_array();
    wr_noise_ = get_parameter("Max_w_r").as_double_array();
    wp_noise_ = get_parameter("Max_w_p").as_double_array();

    // Read both generator limits independently from YAML.
    const auto requested_q_r = get_parameter("q_r").as_int();
    const auto requested_q_p = get_parameter("q_p").as_int();

    // q_r and q_p specify the maximum NUMBER OF COLUMNS of the
    // corrected/reduced rotational and positional generator matrices.
    constexpr int64_t MAX_COLUMNS =
      static_cast<int64_t>(std::numeric_limits<int>::max());
    if (requested_q_r < NR || requested_q_r > MAX_COLUMNS) {
      throw std::runtime_error("q_r must be >= 4 and <= INT_MAX.");
    }
    if (requested_q_p < NP || requested_q_p > MAX_COLUMNS) {
      throw std::runtime_error("q_p must be >= 8 and <= INT_MAX.");
    }
    q_r_ = static_cast<int>(requested_q_r);
    q_p_ = static_cast<int>(requested_q_p);
    weight_r_ = get_parameter("Wr").as_double_array();
    weight_p_ = get_parameter("Wp").as_double_array();

    init_r_ = get_parameter("initial_halfwidth_r").as_double_array();
    init_p_ = get_parameter("initial_halfwidth_p").as_double_array();
    publish_diagnostics_ = get_parameter("publish_diagnostics").as_bool();

    checkVector(xu_, 6, "Xu", false);
    checkVector(xv_, 12, "Xv", false);
    checkVector(xr_, 12, "Xr", false);

    checkVector(nr_, 2, "Max_n_r", true);
    checkVector(np_, 4, "Max_n_p", true);
    checkVector(wr_noise_, 2, "Max_w_r", true);
    checkVector(wp_noise_, 4, "Max_w_p", true);
    checkVector(weight_r_, 4, "Wr", true);
    checkVector(weight_p_, 8, "Wp", true);
    checkVector(init_r_, 4, "initial_halfwidth_r", true);
    checkVector(init_p_, 8, "initial_halfwidth_p", true);

    if (my_id_.empty() || !std::isfinite(dt_) || dt_ <= 0.0 ||
        !std::isfinite(gravity_) || gravity_ <= 0.0 ||
        !std::isfinite(startup_delay_sec_) || startup_delay_sec_ < 0.0 ||
        q_r_ < NR || q_p_ < NP) {
      throw std::runtime_error(
        "Invalid my_id, Ts, gravity, startup_delay_sec, or reduction order "
        "(q_r >= 4, q_p >= 8 required).");
    }
    if (nr_[0] <= 0.0 || nr_[1] <= 0.0 ||
        std::any_of(np_.begin(), np_.end(), [](double v) {return v <= 0.0;})) {
      throw std::runtime_error(
        "Max_n_r/Max_n_p must be strictly positive to keep corrections well-posed.");
    }

    /*
    ===========================================================================
    3. BUILD THE CONSTANT MATLAB DYNAMICS AND NOISE MATRICES
    ===========================================================================
    */
    buildDynamicsMatrices();
    resetFilter();

    /*
    ===========================================================================
    4. ROS SUBSCRIPTIONS / PUBLISHERS
    ===========================================================================
    All callbacks share a MutuallyExclusive callback group. This also works
    under a MultiThreadedExecutor: packet + armed-state changes cannot race
    against an IMU filter cycle.
    */
    callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;

    subscriber_arm_ = create_subscription<mavros_msgs::msg::State>(
      "/" + my_id_ + "/mavros/state", rclcpp::QoS(10),
      std::bind(&ZkfMultiRate::onArmed, this, std::placeholders::_1), options);

    subscriber_nav_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "/" + my_id_ + "/observer/data_sensors", rclcpp::SensorDataQoS(),
      std::bind(&ZkfMultiRate::onNavigation, this, std::placeholders::_1), options);

    subscriber_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      "/" + my_id_ + "/comunication/imu_ext/data", rclcpp::SensorDataQoS(),
      std::bind(&ZkfMultiRate::onImu, this, std::placeholders::_1), options);

    const std::string prefix = "/" + my_id_ + "/observer/";
    /*
    state_pub_ = create_publisher<asv_interfaces::msg::StateObserver>(
      prefix + "state_observer_zkf_multi_rate", rclcpp::SensorDataQoS());

    lowrate_pub_ = create_publisher<asv_interfaces::msg::StateObserver>(
      prefix + "state_observer_zkf_multi_rate_lowrate", rclcpp::SensorDataQoS());

    min_pub_ = create_publisher<asv_interfaces::msg::StateObserver>(
      prefix + "state_observer_zkf_multi_rate_min", rclcpp::SensorDataQoS());

    max_pub_ = create_publisher<asv_interfaces::msg::StateObserver>(
      prefix + "state_observer_zkf_multi_rate_max", rclcpp::SensorDataQoS());
    */
    lowrate_pub_ = create_publisher<asv_interfaces::msg::StateObserver>(
      prefix + "state_observer_zkf_multi_rate_lowrate", rclcpp::SensorDataQoS());

    full_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      prefix + "state_zkf_multi_rate", rclcpp::SensorDataQoS());

    full_min_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      prefix + "state_zkf_multi_rate_min", rclcpp::SensorDataQoS());

    full_max_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      prefix + "state_zkf_multi_rate_max", rclcpp::SensorDataQoS());

    diagnostics_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      prefix + "zkf_multi_rate_diagnostics", rclcpp::SensorDataQoS());

    RCLCPP_INFO(
      get_logger(),
      "zkf_multi_rate started for %s; dt=%.4f s; output at IMU rate, "
      "full update only when navigation packet is fresh; "
      "startup delay after arming = %.3f s.",
      my_id_.c_str(), dt_, startup_delay_sec_);
    RCLCPP_INFO(
      get_logger(),
      "Generator limits: q_r=%d, q_p=%d "
      "(limits applied independently after correction/reduction).",
      q_r_, q_p_);
  }

private:
  /*
  =============================================================================
  FILTER DIMENSIONS AND STATE HOLDERS
  =============================================================================
  */
  static constexpr int NR = 4;
  static constexpr int NP = 8;
  static constexpr int NX = 12;
  static constexpr double PI = 3.1415926535897932384626433832795;
  static constexpr double TWO_PI = 2.0 * PI;

  struct Zonotope
  {
    Eigen::VectorXd c;  // center
    Eigen::MatrixXd H;  // generators; each column represents [-1,+1] error
  };

  struct NavigationPacket
  {
    double x = 0.0;
    double y = 0.0;
    double psi = 0.0;
    double r_low = 0.0;
    double delta_diff = 0.0;
    double delta_mean = 0.0;
    double beta = 0.0;
    double delta_left = 0.0;
    double delta_right = 0.0;
    bool valid = false;
  };

  struct ImuSample
  {
    double ax = 0.0;   // body-frame acceleration AFTER gravity compensation
    double ay = 0.0;
    double r = 0.0;    // yaw rate, signed like the UKF's +r convention
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    bool valid = false;
  };

  enum OperatingRegion {REGION_FF, REGION_FB, REGION_BF, REGION_BB};

  /*
  =============================================================================
  PARAMETER VALIDATION / MATRIX HELPERS
  =============================================================================
  */
  static void checkVector(const std::vector<double> &v, std::size_t required,
                          const char *name, bool nonnegative)
  {
    if (v.size() != required) {
      throw std::runtime_error(std::string(name) + " has incorrect vector size.");
    }
    for (double value : v) {
      if (!std::isfinite(value) || (nonnegative && value < 0.0)) {
        throw std::runtime_error(std::string(name) +
                                 " must have finite values (nonnegative when required).");
      }
    }
  }

  static Eigen::MatrixXd diagonalMatrix(const std::vector<double> &values)
  {
    const Eigen::Index n = static_cast<Eigen::Index>(values.size());
    Eigen::MatrixXd D = Eigen::MatrixXd::Zero(n, n);
    for (Eigen::Index i = 0; i < n; ++i) D(i, i) = values[static_cast<std::size_t>(i)];
    return D;
  }

  static bool finiteMatrix(const Eigen::MatrixXd &a)
  {
    return a.allFinite();
  }

  // Remove every exactly-zero generator column (as MATLAB filterCore and
  // predict both do). Keep a valid n-by-0 matrix if all columns vanish.
  static Eigen::MatrixXd removeZeroColumns(const Eigen::MatrixXd &H)
  {
    int count = 0;
    for (Eigen::Index j = 0; j < H.cols(); ++j) {
      if ((H.col(j).array() != 0.0).any()) ++count;
    }
    Eigen::MatrixXd out(H.rows(), count);
    int dst = 0;
    for (Eigen::Index j = 0; j < H.cols(); ++j) {
      if ((H.col(j).array() != 0.0).any()) {
        out.col(dst++) = H.col(j);
      }
    }
    return out;
  }

  // Concatenate generator blocks as in MATLAB [H1,H2,...].
  static Eigen::MatrixXd concat(const Eigen::MatrixXd &a,
                                 const Eigen::MatrixXd &b)
  {
    if (a.rows() != b.rows()) throw std::runtime_error("Generator row mismatch.");
    Eigen::MatrixXd result(a.rows(), a.cols() + b.cols());
    result.leftCols(a.cols()) = a;
    result.rightCols(b.cols()) = b;
    return result;
  }

  // Verified against uploaded zkf_aligned_box.m:
  // alignedBox(B) = diag(sum(abs(B),2)).
  // A box enclosing the zonotope generated by B, with exactly n generators.
  static Eigen::MatrixXd alignedBox(const Eigen::MatrixXd &B)
  {
    const Eigen::VectorXd radii = B.cwiseAbs().rowwise().sum();
    return Eigen::MatrixXd(radii.asDiagonal());
  }

  static Eigen::VectorXd boundRadius(const Zonotope &z)
  {
    return z.H.cwiseAbs().rowwise().sum();
  }

  /*
  =============================================================================
  FULL / IMU ZONOTOPIC CORRECTION
  =============================================================================
  Direct port of ZKF_Cybership_A.m::filterCore:
  Unlike legacy Zonotopo.cpp, MATLAB uses P = H*H' (no W multiplier).
  W is used ONLY to sort generators during reduction.
     P = H H'
     S = C P C' + R R'
     L = (P C') / S
     c+ = c + L(y-Cc)
     H+ = [(I-LC)H, -L R]

  R contains ERROR GENERATOR half-widths, not covariance standard deviations.
  Solve rather than explicitly invert S; a small fallback diagonal ensures
  numerical robustness if nearly unobservable directions make S singular.
  */
  Zonotope filterCore(const Zonotope &prior, const Eigen::VectorXd &y,
                      const Eigen::MatrixXd &C, const Eigen::MatrixXd &R) const
  {
    const Eigen::MatrixXd P = prior.H * prior.H.transpose();
    const Eigen::MatrixXd PCt = P * C.transpose();
    Eigen::MatrixXd S = C * PCt + R * R.transpose();

    Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
    if (ldlt.info() != Eigen::Success ||
        (ldlt.vectorD().array().abs() < 1e-15).any()) {
      S.diagonal().array() += 1e-12;
      ldlt.compute(S);
      if (ldlt.info() != Eigen::Success) {
        throw std::runtime_error("ZKF update failed to factor measurement spread.");
      }
    }

    // PCt * S^-1 (S is symmetric).
    const Eigen::MatrixXd L = ldlt.solve(PCt.transpose()).transpose();
    const Eigen::MatrixXd IKC =
      Eigen::MatrixXd::Identity(prior.c.size(), prior.c.size()) - L * C;

    Zonotope posterior;
    posterior.c = prior.c + L * (y - C * prior.c);
    posterior.H = removeZeroColumns(concat(IKC * prior.H, -L * R));

    if (!posterior.c.allFinite() || !finiteMatrix(posterior.H)) {
      throw std::runtime_error("Nonfinite zonotope after correction.");
    }
    return posterior;
  }

  /*
  =============================================================================
  WEIGHTED GENERATOR REDUCTION
  =============================================================================
  Direct port of MATLAB::reduceCore:
  Do not reuse Zonotopo.cpp::reduccionOrden: its Q construction indexes
  generator columns as if they were state rows, and may zero discarded
  uncertainty for practical reduction limits.
   - calculate d_j = H_j' * W * H_j
   - sort by descending importance
   - keep q-n largest generators
   - enclose all others with diag(sum(abs(H_small),2))

  'order' is maximum NUMBER OF GENERATOR COLUMNS, not order/n.
  */
  static void reduceCore(Zonotope &z, int order, const Eigen::MatrixXd &W)
  {
    const int n = static_cast<int>(z.c.size());
    const int p = static_cast<int>(z.H.cols());
    if (p <= order) return;
    if (order < n) throw std::runtime_error("Reduction order < state dimension.");

    std::vector<int> idx(static_cast<std::size_t>(p));
    std::iota(idx.begin(), idx.end(), 0);
    std::vector<double> importance(static_cast<std::size_t>(p));

    for (int j = 0; j < p; ++j) {
      importance[static_cast<std::size_t>(j)] =
        z.H.col(j).dot(W * z.H.col(j));
    }
    // Stable sort preserves generator order for ties, improving repeatability.
    std::stable_sort(idx.begin(), idx.end(), [&importance](int a, int b) {
      return importance[static_cast<std::size_t>(a)] >
             importance[static_cast<std::size_t>(b)];
    });

    const int keep = order - n;
    Eigen::MatrixXd Hlarge(n, keep);
    Eigen::VectorXd small_radius = Eigen::VectorXd::Zero(n);
    for (int j = 0; j < p; ++j) {
      if (j < keep) {
        Hlarge.col(j) = z.H.col(idx[static_cast<std::size_t>(j)]);
      } else {
        small_radius += z.H.col(idx[static_cast<std::size_t>(j)]).cwiseAbs();
      }
    }

    z.H = concat(Hlarge, Eigen::MatrixXd(small_radius.asDiagonal()));
  }

  /*
  =============================================================================
  EXACT TRIGONOMETRIC INTERVAL ENCLOSURES
  =============================================================================
  Verified against uploaded zkf_max_min_trig.m.
  It includes endpoint and periodic critical-point values; for intervals
  covering at least 2*pi, both functions range over [-1,+1].
  This implementation tests periodic critical points directly without the
  MATLAB loop shifting psi_min to [0,2*pi); the numerical bounds are equal.
  Return [low,high] for each trigonometric function.
  */
  static std::pair<double, double> trigBounds(double lo, double hi, bool cosine)
  {
    if (lo > hi) std::swap(lo, hi);
    if (!std::isfinite(lo) || !std::isfinite(hi)) {
      throw std::runtime_error("Invalid heading interval.");
    }
    if (hi - lo >= TWO_PI) return {-1.0, 1.0};

    const auto f = [cosine](double a) {
      return cosine ? std::cos(a) : std::sin(a);
    };
    double lower = std::min(f(lo), f(hi));
    double upper = std::max(f(lo), f(hi));

    // All extrema of sin/cos are separated by pi.
    const double base = cosine ? 0.0 : 0.5 * PI;
    const double k0 = std::ceil((lo - base) / PI);
    const double k1 = std::floor((hi - base) / PI);
    for (long long k = static_cast<long long>(k0);
         k <= static_cast<long long>(k1); ++k) {
      const double val = f(base + static_cast<double>(k) * PI);
      lower = std::min(lower, val);
      upper = std::max(upper, val);
    }
    return {std::max(-1.0, lower), std::min(1.0, upper)};
  }

  /*
  =============================================================================
  INTERVAL MIDPOINT/RADIUS FOR UNCERTAIN HEADING -- VERIFIED MATLAB PORT
  =============================================================================
  Mirrors zkf_rad_mid.m line-for-line algebraically:

    Rmin = [cos_min, -sin_max; sin_min, cos_min]
    Rmax = [cos_max, -sin_min; sin_max, cos_max]
    Amin(0:1,2:3) = Ap(0:1,2:3) * Rmin
    Amax(0:1,2:3) = Ap(0:1,2:3) * Rmax
    midpoint = (Amin+Amax)/2; radius = (Amax-Amin)/2

  MATLAB uses 1-based array indices; Eigen uses 0-based indices.
  =============================================================================
  */
  static std::pair<Eigen::MatrixXd, Eigen::MatrixXd> radMid(
    const Eigen::MatrixXd &Ap,
    const std::pair<double, double> &cos_bounds,
    const std::pair<double, double> &sin_bounds)
  {
    Eigen::Matrix2d Rmin, Rmax;
    Rmin << cos_bounds.first, -sin_bounds.second,
            sin_bounds.first, cos_bounds.first;
    Rmax << cos_bounds.second, -sin_bounds.first,
            sin_bounds.second, cos_bounds.second;

    Eigen::MatrixXd Amin = Ap;
    Eigen::MatrixXd Amax = Ap;
    Amin.block(0, 2, 2, 2) = Ap.block(0, 2, 2, 2) * Rmin;
    Amax.block(0, 2, 2, 2) = Ap.block(0, 2, 2, 2) * Rmax;

    return {(Amax - Amin) * 0.5, (Amax + Amin) * 0.5};
  }

  /*
  =============================================================================
  DYNAMICS / MEASUREMENT MATRIX INITIALIZATION
  =============================================================================
  MATLAB:
   Ar = [1 dt 0 0; 0 1 dt 0; 0 0 1 0; 0 0 0 1]
   Ap = [I2 dt I2 0 0; 0 I2 dt I2 0; 0 0 I2 0; 0 0 0 I2]
  The position/velocity coupling in Ap is replaced by dt*R(psi) in
  prediction; this corresponds to the interval operation zkf_rad_mid.
  */
  void buildDynamicsMatrices()
  {
    Ar_ = Eigen::MatrixXd::Identity(NR, NR);
    Ar_(0, 1) = dt_;
    Ar_(1, 2) = dt_;

    Ap_ = Eigen::MatrixXd::Identity(NP, NP);
    Ap_.block(0, 2, 2, 2) = dt_ * Eigen::Matrix2d::Identity();
    Ap_.block(2, 4, 2, 2) = dt_ * Eigen::Matrix2d::Identity();

    BwrQr_ = Eigen::MatrixXd::Zero(NR, 2);
    BwrQr_(2, 0) = dt_ * wr_noise_[0];
    BwrQr_(3, 1) = dt_ * wr_noise_[1];

    BwpQp_ = Eigen::MatrixXd::Zero(NP, 4);
    for (int i = 0; i < 4; ++i) {
      BwpQp_(i + 4, i) = dt_ * wp_noise_[static_cast<std::size_t>(i)];
    }

    Cr_full_ = Eigen::MatrixXd::Zero(2, NR);
    Cr_full_(0, 0) = 1.0;  // psi
    Cr_full_(1, 1) = 1.0;  // r + gyro bias
    Cr_full_(1, 3) = 1.0;
    Cr_imu_ = Cr_full_.bottomRows(1);
    Rr_full_ = diagonalMatrix(nr_);
    Rr_imu_ = Eigen::MatrixXd::Constant(1, 1, nr_[1]);

    Cp_full_ = Eigen::MatrixXd::Zero(4, NP);
    Cp_full_(0, 0) = 1.0;  // GPS x
    Cp_full_(1, 1) = 1.0;  // GPS y
    Cp_full_(2, 4) = 1.0;  // sigma_u_e + accelerometer bias x
    Cp_full_(2, 6) = 1.0;
    Cp_full_(3, 5) = 1.0;  // sigma_v_e + accelerometer bias y
    Cp_full_(3, 7) = 1.0;
    Cp_imu_ = Cp_full_.bottomRows(2);

    Rp_full_ = diagonalMatrix(np_);
    Rp_imu_ = diagonalMatrix({np_[2], np_[3]});

    Wr_ = diagonalMatrix(weight_r_);
    Wp_ = diagonalMatrix(weight_p_);
  }

  /*
  =============================================================================
  RESET / INITIALIZATION
  =============================================================================
  The first VALID navigation packet supplies initial position, psi and r.
  MATLAB identity generators become configurable diagonal initial half-widths.
  */
  void resetFilter()
  {
    initialized_ = false;
    fresh_navigation_ = false;
    latest_navigation_ = NavigationPacket{};
    nav_for_cycle_ = NavigationPacket{};

    zr_prior_.c = Eigen::VectorXd::Zero(NR);
    zr_prior_.H = diagonalMatrix(init_r_);
    zp_prior_.c = Eigen::VectorXd::Zero(NP);
    zp_prior_.H = diagonalMatrix(init_p_);

    zr_post_ = zr_prior_;
    zp_post_ = zp_prior_;
    last_full_update_ = false;
    last_used_psi_ = 0.0;
  }

  void initialize(const NavigationPacket &packet)
  {
    zr_prior_.c << packet.psi, packet.r_low, 0.0, 0.0;
    zr_prior_.H = diagonalMatrix(init_r_);

    zp_prior_.c << packet.x, packet.y, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    zp_prior_.H = diagonalMatrix(init_p_);

    zr_post_ = zr_prior_;
    zp_post_ = zp_prior_;
    initialized_ = true;
    RCLCPP_INFO(get_logger(), "ZKF initialized: x=%.3f y=%.3f psi=%.3f r=%.3f",
                packet.x, packet.y, packet.psi, packet.r_low);
  }

  /*
  =============================================================================
  HIGH-RATE IMU PREPROCESSING: USE SAME AXIS SIGNS AS PROVIDED UKF
  =============================================================================
  The supplied UKF transforms:
     ax_like = imu.linear_acceleration.x
     ay_like = -imu.linear_acceleration.y
     r_like  = -imu.angular_velocity.z
     roll = roll_raw; pitch = -pitch_raw
     gx = gravity * sin(pitch)
     gy = -gravity * sin(roll) * cos(pitch)
  and subtracts gx,gy from ax_like,ay_like.

  MATLAB performs its gravity compensation inside correct(); here the
  SAME PHYSICAL COMPENSATION is performed before correction so the residual
  has no duplicate gravity term. Verify signs on the real ASV before use.
  */
  ImuSample transformImu(const sensor_msgs::msg::Imu &msg) const
  {
    ImuSample s;
    const double qx = msg.orientation.x;
    const double qy = msg.orientation.y;
    const double qz = msg.orientation.z;
    const double qw = msg.orientation.w;
    const double norm = std::sqrt(qx*qx + qy*qy + qz*qz + qw*qw);
    if (!std::isfinite(norm) || norm < 1e-12) {
      return s;   // valid remains false
    }

    tf2::Quaternion q(qx/norm, qy/norm, qz/norm, qw/norm);
    double raw_roll = 0.0, raw_pitch = 0.0, raw_yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(raw_roll, raw_pitch, raw_yaw);
    (void)raw_yaw;

    const double roll = raw_roll;
    const double pitch = -raw_pitch;
    const double gx = gravity_ * std::sin(pitch);
    const double gy = -gravity_ * std::sin(roll) * std::cos(pitch);

    s.ax = msg.linear_acceleration.x - gx;
    s.ay = -msg.linear_acceleration.y - gy;
    s.r = -msg.angular_velocity.z;
    s.valid = std::isfinite(s.ax) && std::isfinite(s.ay) && std::isfinite(s.r);
    const bool empty_stamp = (msg.header.stamp.sec == 0 && msg.header.stamp.nanosec == 0);
    s.stamp = empty_stamp ? now() : rclcpp::Time(msg.header.stamp);
    return s;
  }

  /*
  =============================================================================
  IDENTIFIED CONTROL ACCELERATIONS Gu, Gv, Gr (UKF INPUT-GAIN MODEL)
  =============================================================================
  Input terms hold the most recent low-rate delta_* values between samples.
  'region' depends on the left/right motor signs exactly as in UKF.

  This replaces the DIFFERENT Cybership MATLAB tau and invM model:
     MATLAB:  invM * tau
     here:    [Gu, Gv, Gr]^T
  */
  static OperatingRegion getRegion(const NavigationPacket &nav)
  {
    if (nav.delta_left >= 0.0 && nav.delta_right >= 0.0) return REGION_FF;
    if (nav.delta_left >= 0.0 && nav.delta_right < 0.0) return REGION_FB;
    if (nav.delta_left < 0.0 && nav.delta_right >= 0.0) return REGION_BF;
    return REGION_BB;
  }

  Eigen::Vector3d inputAcceleration(const NavigationPacket &nav) const
  {
    const double d = nav.delta_mean;
    const double e = nav.delta_diff;
    const double quadratic = d*d + 0.25*e*e;
    const double gu = xu_[4]*quadratic + xu_[5]*d;
    const auto lateral = [d,e,quadratic](const std::vector<double> &v, int region) {
      const double common = v[9]*d*e + 0.5*v[11]*e;
      if (region == REGION_FB) return v[8]*quadratic + common + v[10]*d;
      if (region == REGION_BF) return -v[8]*quadratic + common - v[10]*d;
      return common;  // FF / BB
    };
    const int region = static_cast<int>(getRegion(nav));
    return Eigen::Vector3d(gu, lateral(xv_, region), lateral(xr_, region));
  }

  /*
  =============================================================================
  IDENTIFIED HYDRODYNAMIC ACCELERATION SIGMA_M
  =============================================================================
  Uses the same Xu/Xv/Xr hydrodynamic polynomial expressions as the supplied
  UKF. The Cybership-specific zkf_sigma_model(nu,Vessel) is intentionally
  replaced by this vessel's existing identified acceleration model.
  */
  Eigen::Vector3d sigmaModel(double u, double v, double r) const
  {
    const double su =
      xu_[0]*u*std::abs(u) + xu_[1]*v*r + xu_[2]*r*r + xu_[3]*u;

    const double sv =
      xv_[0]*v*std::abs(v) + xv_[1]*u*std::abs(r) +
      xv_[2]*r*std::abs(v) + xv_[3]*r*std::abs(r) +
      xv_[4]*u*v + xv_[5]*u*r + xv_[6]*v + xv_[7]*r;

    const double sr =
      xr_[0]*v*std::abs(v) + xr_[1]*v*std::abs(r) +
      xr_[2]*r*std::abs(v) + xr_[3]*r*std::abs(r) +
      xr_[4]*u*v + xr_[5]*u*r + xr_[6]*v + xr_[7]*r;

    return Eigen::Vector3d(su, sv, sr);
  }

  /*
  =============================================================================
  ONE CORRECTION CYCLE -- PORT OF MATLAB correct()
  =============================================================================
  A fresh low-rate packet gives FULL update [GPS x, GPS y, compass psi]
  combined with CURRENT IMU accelerometer/gyro. Otherwise IMU-ONLY.
  */
  void correct(const ImuSample &imu, bool full_update)
  {
    last_full_update_ = full_update;

    // ------------------------------------------------------------------------
    // A. ROTATIONAL CORRECTION (gyro and, when available, compass)
    // ------------------------------------------------------------------------
    Zonotope zr_corrected;
    if (full_update) {
      // Align a potentially wrapped compass heading to the near-continuous
      // zonotope center, identical to MATLAB atan2(sin(dpsi),cos(dpsi)).
      const double psi_meas = nav_for_cycle_.psi;
      const double dpsi = std::atan2(
        std::sin(psi_meas - zr_prior_.c(0)),
        std::cos(psi_meas - zr_prior_.c(0)));
      const double psi_used = zr_prior_.c(0) + dpsi;
      last_used_psi_ = psi_used;

      Eigen::Vector2d yr(psi_used, imu.r);
      zr_corrected = filterCore(zr_prior_, yr, Cr_full_, Rr_full_);
    } else {
      Eigen::VectorXd yr(1);
      yr(0) = imu.r;
      zr_corrected = filterCore(zr_prior_, yr, Cr_imu_, Rr_imu_);
    }
    // Rotational generator-column cap configured by YAML parameter q_r.
    reduceCore(zr_corrected, q_r_, Wr_);

    // ------------------------------------------------------------------------
    // B. MODELED DYNAMICS FOR IMU ACCELERATION MEASUREMENT (MATLAB PRIOR)
    //    use PRIOR positional u,v and CORRECTED yaw rate.
    // ------------------------------------------------------------------------
    const Eigen::Vector3d sig_meas =
      sigmaModel(zp_prior_.c(2), zp_prior_.c(3), zr_corrected.c(1));
    const Eigen::Vector3d G = inputAcceleration(nav_for_cycle_);

    // MATLAB: au_tilde = (ax_raw - gravity_projection) - G_u - sigma_u
    //         av_tilde = (ay_raw - gravity_projection) - G_v - sigma_v
    // Here ax/ay were already gravity-compensated in transformImu().
    const double au_tilde = imu.ax - G(0) - sig_meas(0);
    const double av_tilde = imu.ay - G(1) - sig_meas(1);

    // ------------------------------------------------------------------------
    // C. POSITIONAL CORRECTION: GPS present only when a FRESH nav packet arrived
    // ------------------------------------------------------------------------
    Zonotope zp_corrected;
    if (full_update) {
      Eigen::Vector4d yp(
        nav_for_cycle_.x, nav_for_cycle_.y, au_tilde, av_tilde);
      zp_corrected = filterCore(zp_prior_, yp, Cp_full_, Rp_full_);
    } else {
      Eigen::Vector2d yp(au_tilde, av_tilde);
      zp_corrected = filterCore(zp_prior_, yp, Cp_imu_, Rp_imu_);
    }
    // Positional generator-column cap configured by YAML parameter q_p.
    reduceCore(zp_corrected, q_p_, Wp_);

    // MATLAB exposes the posteriors BEFORE its next prediction.
    zr_post_ = std::move(zr_corrected);
    zp_post_ = std::move(zp_corrected);
  }

  /*
  =============================================================================
  ONE PREDICTION CYCLE -- PORT OF MATLAB predict()
  =============================================================================
  1. sigma_model uses the CORRECTED posterior u,v,r.
  2. The heading interval comes from fresh compass +/- bound, or from
     the POSTERIOR zonotope generators if no full update.
  3. Rotation prediction:
        cr- = Ar*cr+ + dt*(Gr + sigma_r),  (applies in r component)
        Hr- = [Ar*Hr+, Bwr*Qr]
  4. Positional prediction:
        cp- = mid(Ap)*cp+ + dt*(Gu,Gv,sigma_u,sigma_v in their rows)
        Hp- = [mid(Ap)*Hp+, box(rad(Ap)*abs(Hp+)),
               box(rad(Ap)*abs(cp+)), Bwp*Qp]
  */
  void predict()
  {
    const Eigen::Vector3d G = inputAcceleration(nav_for_cycle_);
    const Eigen::Vector3d sigma =
      sigmaModel(zp_post_.c(2), zp_post_.c(3), zr_post_.c(1));

    double psi_lo = 0.0;
    double psi_hi = 0.0;
    if (last_full_update_) {
      psi_lo = last_used_psi_ - nr_[0];
      psi_hi = last_used_psi_ + nr_[0];
    } else {
      const double radius = zr_post_.H.row(0).cwiseAbs().sum();
      psi_lo = zr_post_.c(0) - radius;
      psi_hi = zr_post_.c(0) + radius;
    }

    // Intervals from supplied zkf_max_min_trig.m: cosine and sine extrema.
    const auto cb = trigBounds(psi_lo, psi_hi, true);
    const auto sb = trigBounds(psi_lo, psi_hi, false);

    // Rotation center prediction, same as MATLAB:
    //   cr_pred = Ar*cr_post + Br*tau + Drm*sigma_r
    // with the identified model already expressed in acceleration units.
    zr_prior_.c = Ar_ * zr_post_.c;
    zr_prior_.c(1) += dt_ * (G(2) + sigma(2));
    zr_prior_.H = removeZeroColumns(concat(Ar_ * zr_post_.H, BwrQr_));

    // Exact block construction in supplied zkf_rad_mid.m:
    // rA = (Amax-Amin)/2 and mA = (Amax+Amin)/2.
    const auto radius_and_midpoint = radMid(Ap_, cb, sb);
    const Eigen::MatrixXd &radA = radius_and_midpoint.first;
    const Eigen::MatrixXd &midA = radius_and_midpoint.second;

    zp_prior_.c = midA * zp_post_.c;
    zp_prior_.c(2) += dt_ * (G(0) + sigma(0));
    zp_prior_.c(3) += dt_ * (G(1) + sigma(1));

    const Eigen::MatrixXd H1 = midA * zp_post_.H;
    const Eigen::MatrixXd H2 = alignedBox(radA * zp_post_.H.cwiseAbs());
    const Eigen::MatrixXd H3 = alignedBox(radA * zp_post_.c.cwiseAbs());

    Eigen::MatrixXd H_state = removeZeroColumns(concat(concat(H1, H2), H3));
    zp_prior_.H = removeZeroColumns(concat(H_state, BwpQp_));

    if (!zr_prior_.c.allFinite() || !zp_prior_.c.allFinite() ||
        !zr_prior_.H.allFinite() || !zp_prior_.H.allFinite()) {
      throw std::runtime_error("Nonfinite zonotope after prediction.");
    }
  }

  /*
  =============================================================================
  STATE & AXIS-ALIGNED INTERVAL EXTRACTION
  =============================================================================
  Same 12-state order and min/max computation as MATLAB::updateOutputs().
  */
  Eigen::VectorXd extractState(const Eigen::VectorXd &p,
                                const Eigen::VectorXd &r) const
  {
    Eigen::VectorXd x(NX);
    x << p(0), p(1), r(0), p(2), p(3), r(1),
         p(6), p(7), r(3), p(4), p(5), r(2);
    return x;
  }

  asv_interfaces::msg::StateObserver asObserverMessage(
    const Eigen::VectorXd &x, const rclcpp::Time &stamp) const
  {
    asv_interfaces::msg::StateObserver msg;
    msg.header.frame_id = my_id_;
    msg.header.stamp = stamp;
    msg.point.x = x(0);
    msg.point.y = x(1);
    msg.point.z = x(2);
    msg.velocity.x = x(3);
    msg.velocity.y = x(4);
    msg.velocity.z = x(5);
    msg.disturbances.x = x(9);
    msg.disturbances.y = x(10);
    msg.disturbances.z = x(11);
    return msg;
  }

  static std_msgs::msg::Float64MultiArray asVectorMessage(
    const Eigen::VectorXd &x)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.reserve(static_cast<std::size_t>(x.size()));
    for (Eigen::Index i = 0; i < x.size(); ++i) msg.data.push_back(x(i));
    return msg;
  }

  /*
  =============================================================================
  PUBLISH CURRENT POSTERIOR (BEFORE prediction())
  =============================================================================
   * high rate: compact center / full 12-state vector / min / max
   * low rate: compact posterior ONLY when GPS/compass was fused
   * diagnostics: [used_full, H_r_post_cols, H_p_post_cols,
                   H_r_next_prior_cols, H_p_next_prior_cols]
     diagnostics are produced after predict() so their last two entries refer
     to the NEXT prior while all published estimated states refer to CURRENT
     posterior.
  */
  void publishPosterior(const rclcpp::Time &stamp, bool full_update)
  {
    const Eigen::VectorXd rp = boundRadius(zr_post_);
    const Eigen::VectorXd pp = boundRadius(zp_post_);
    const Eigen::VectorXd center = extractState(zp_post_.c, zr_post_.c);
    const Eigen::VectorXd low = extractState(zp_post_.c - pp, zr_post_.c - rp);
    const Eigen::VectorXd high = extractState(zp_post_.c + pp, zr_post_.c + rp);

    /*
    state_pub_->publish(asObserverMessage(center, stamp));
    min_pub_->publish(asObserverMessage(low, stamp));
    max_pub_->publish(asObserverMessage(high, stamp));
    */
    full_pub_->publish(asVectorMessage(center));
    full_min_pub_->publish(asVectorMessage(low));
    full_max_pub_->publish(asVectorMessage(high));
    if (full_update) {
      lowrate_pub_->publish(asObserverMessage(center, stamp));
    }
  }

  /*
  =============================================================================
  STARTUP DELAY / ARMED STATE MACHINE
  =============================================================================
  Desired sequence:
      DISARMED
        -> MAVROS armed=true (rising edge)
        -> reset all state and navigation cache
        -> WAIT startup_delay_sec (ignore both IMU and navigation packets)
        -> accept a NEW navigation packet and a valid IMU sample
        -> initialize / perform normal multi-rate filtering

  Why reject navigation during the wait?
  --------------------------------------
  Float32MultiArray has no timestamp, so caching it while disarmed/waiting
  could initialize the filter from PRE-ARM or WARM-UP data. By discarding
  these packets, the first usable navigation packet must have arrived after
  the startup interval.

  Repeated armed=true messages do not restart the delay.
  Every armed=false transition resets estimates and all cached samples.
  A ROS clock is used so this also follows /clock during rosbag simulation.
  */
  bool startupDelayActive() const
  {
    if (!armed_) {
      return true;
    }
    // A negative elapsed time (e.g. a ROS /clock reset) also keeps the filter
    // waiting instead of allowing premature initialization.
    const double elapsed = (now() - armed_since_).seconds();
    return !std::isfinite(elapsed) || elapsed < startup_delay_sec_;
  }

  void onArmed(const mavros_msgs::msg::State::SharedPtr msg)
  {
    if (armed_ == msg->armed) {
      return;  // Same state; keep current timer and filter.
    }

    armed_ = msg->armed;
    resetFilter();  // Rising AND falling edge: never reuse stale navigation.

    if (armed_) {
      armed_since_ = now();
      RCLCPP_INFO(get_logger(),
                  "ASV armed. ZKF will ignore measurements for %.3f s, "
                  "then wait for a new navigation packet.",
                  startup_delay_sec_);
    } else {
      RCLCPP_INFO(get_logger(),
                  "ASV disarmed. ZKF reset; filtering and publishing stopped.");
    }
  }

  /*
  =============================================================================
  CALLBACK: LOW RATE OBSERVER / GPS-COMPASS PACKET
  =============================================================================
  Float32MultiArray does NOT have header stamps. Each callback marks the
  packet fresh, consumed only once at the NEXT IMU callback.
  Control inputs persist between packets (zero-order hold).
  */
  void onNavigation(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    // Do not cache a packet recorded before arming or during the warm-up.
    // A fresh packet AFTER this wait is required to initialize the ZKF.
    if (!armed_ || startupDelayActive()) {
      return;
    }

    if (msg->data.size() < 9) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "data_sensors must have >=9 elements.");
      return;
    }
    for (int i = 0; i < 9; ++i) {
      if (!std::isfinite(msg->data[static_cast<std::size_t>(i)])) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Rejecting navigation packet with NaN/Inf.");
        return;
      }
    }

    latest_navigation_.x = msg->data[0];
    latest_navigation_.y = msg->data[1];
    latest_navigation_.psi = msg->data[2];
    latest_navigation_.r_low = msg->data[3];
    latest_navigation_.delta_diff = msg->data[4];
    latest_navigation_.delta_mean = msg->data[5];
    latest_navigation_.beta = msg->data[6];
    latest_navigation_.delta_left = msg->data[7];
    latest_navigation_.delta_right = msg->data[8];
    latest_navigation_.valid = true;
    fresh_navigation_ = true;
  }

  /*
  =============================================================================
  CALLBACK: HIGH RATE IMU -- MULTI-RATE SCHEDULING
  =============================================================================
  One IMU message => at most ONE full measurement update; otherwise IMU only.
  No timer sends stale IMU measurements back through correction.
  */
  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (!armed_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Waiting for armed=true before starting ZKF.");
      return;
    }
    if (startupDelayActive()) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "ASV armed; waiting %.3f s startup delay before ZKF reads sensors.",
        startup_delay_sec_);
      return;
    }

    const ImuSample imu = transformImu(*msg);
    if (!imu.valid) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Discarded IMU with invalid quaternion or values.");
      return;
    }

    // Take a coherent latest nav/control snapshot at the IMU sample.
    nav_for_cycle_ = latest_navigation_;
    const bool full_update = nav_for_cycle_.valid && fresh_navigation_;

    // Cannot start with IMU-only because x/y/psi are not yet initialized.
    if (!initialized_) {
      if (!full_update) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Waiting for first navigation packet to initialize ZKF.");
        return;
      }
      initialize(nav_for_cycle_);
    }

    // Consume this navigation sample exactly once, even if update fails.
    fresh_navigation_ = false;

    try {
      correct(imu, full_update);         // 1) fusion and reduction
      publishPosterior(imu.stamp, full_update); // 2) current posterior

      const int nr_corr = static_cast<int>(zr_post_.H.cols());
      const int np_corr = static_cast<int>(zp_post_.H.cols());
      predict();                        // 3) prior for NEXT IMU sample

      if (publish_diagnostics_) {
        std_msgs::msg::Float64MultiArray diagnostics;
        diagnostics.data = {
          full_update ? 1.0 : 0.0,
          static_cast<double>(nr_corr),
          static_cast<double>(np_corr),
          static_cast<double>(zr_prior_.H.cols()),
          static_cast<double>(zp_prior_.H.cols())
        };
        diagnostics_pub_->publish(diagnostics);
      }
    } catch (const std::exception &e) {
      // No stale state is silently published at a later time if the filter
      // reaches a nonfinite/singular configuration. Reset and reinitialize.
      RCLCPP_ERROR(get_logger(), "ZKF failed and will reinitialize: %s", e.what());
      resetFilter();
    }
  }

  /*
  =============================================================================
  ROS INTERFACES AND PARAMETERS
  =============================================================================
  Parameters are read at startup (like the MATLAB constructor).
  Configure q_r and q_p independently in YAML and restart the node to apply
  different generator limits. Changing the parameters at runtime does NOT
  update the active caps (no runtime parameter-update callback).
  */
  std::string my_id_;
  double ts_ms_ = 10.0;
  double dt_ = 0.01;
  double gravity_ = 9.81;
  double startup_delay_sec_ = 0.7;
  bool publish_diagnostics_ = true;
  int q_r_ = 300;  // Maximum rotational generator columns after reduction
  int q_p_ = 600;  // Maximum positional generator columns after reduction

  std::vector<double> xu_, xv_, xr_;
  std::vector<double> nr_, np_, wr_noise_, wp_noise_;
  std::vector<double> weight_r_, weight_p_, init_r_, init_p_;

  Eigen::MatrixXd Ar_, Ap_, BwrQr_, BwpQp_;
  Eigen::MatrixXd Cr_full_, Cr_imu_, Cp_full_, Cp_imu_;
  Eigen::MatrixXd Rr_full_, Rr_imu_, Rp_full_, Rp_imu_;
  Eigen::MatrixXd Wr_, Wp_;

  Zonotope zr_prior_, zp_prior_, zr_post_, zp_post_;
  NavigationPacket latest_navigation_, nav_for_cycle_;
  bool armed_ = false;
  // Timestamp captured only on an armed false -> true transition.
  rclcpp::Time armed_since_{0, 0, RCL_ROS_TIME};
  bool initialized_ = false;
  bool fresh_navigation_ = false;
  bool last_full_update_ = false;
  double last_used_psi_ = 0.0;

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr subscriber_arm_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscriber_nav_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscriber_imu_;

  rclcpp::Publisher<asv_interfaces::msg::StateObserver>::SharedPtr state_pub_;
  rclcpp::Publisher<asv_interfaces::msg::StateObserver>::SharedPtr lowrate_pub_;
  rclcpp::Publisher<asv_interfaces::msg::StateObserver>::SharedPtr min_pub_;
  rclcpp::Publisher<asv_interfaces::msg::StateObserver>::SharedPtr max_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr full_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr full_min_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr full_max_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr diagnostics_pub_;
};

/*
===============================================================================
MAIN
===============================================================================
*/
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<ZkfMultiRate>();
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("zkf_multi_rate"),
                 "Failed to start zkf_multi_rate: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
