

#ifndef DIMA_LIO_RELOCATION_H_
#define DIMA_LIO_RELOCATION_H_


#include "dima_lio.h"


namespace LI2Sup{

class DimaLIOReLoc : public DimaLIO {
public:
  DimaLIOReLoc(){
    BASIC::V3 init_t = BASIC::V3(g_init_px, g_init_py, g_init_pz);
    Eigen::Matrix3d init_R = (Eigen::AngleAxisd(g_init_yaw / 180 * M_PI, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(g_init_pitch /180 * M_PI, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(g_init_roll / 180 * M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
                
    BASIC::M3 init_R2 = init_R.cast<BASIC::scalar>();             
      
    re_init_pose_ = BASIC::SE3(BASIC::SO3(init_R2), init_t);
  };
  ~DimaLIOReLoc(){};

  void init() override;

private:
  bool kf_init() override;
  bool map_init() override;
  void UpdateMap() override;
  void Output() override;
  void OnTrackingDiagnostics(const MatchDiagnostics& metrics) override;

  /// Leave tracking and re-run the global NDT+ICP init (auto-recovery or an
  /// injected /initialpose seed). The guess flag plus a fresh obs buffer
  /// route kf_init() through its reset path.
  void StartReinit(const std::string& reason);

private:
  BASIC::CloudPtr init_obs_data_;
  bool flg_get_init_guess_ = false;
  BASIC::SE3 re_init_pose_;

  /// Self-recovery: tracking that stays DEGRADED means the filter diverged
  /// (position runs away, map queries return nothing and the score freezes
  /// at zero). The old flow stayed in stateProcess forever, so one
  /// degradation killed the session until a full restart. Instead, re-run
  /// the global NDT+ICP init from the last clearly-healthy pose.
  int degraded_frames_ = 0;
  double degraded_since_ = 0.0;
  double last_reinit_time_ = -1e9;
  BASIC::SE3 last_good_pose_;
  bool has_good_pose_ = false;
};

} // namespace END.

#endif


