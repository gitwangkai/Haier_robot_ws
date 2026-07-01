#include <synchronizer.h>

cSynchronizer::cSynchronizer() {
  // ROS_INFO("Initing synchronizer...");
}

void cSynchronizer::synchronizeLaserOdom(const std::vector<messageIO::odometerData> &odom_data,
                                        const std::vector<cScanMatch::csm_results> &csm_results,
                                        std::vector<cSynchronizer::sync_data> &sync_results) {

  if (odom_data.size() < 2 || csm_results.size() <= 5) {
    return;
  }

  auto interpolate_velocity = [&odom_data](const rclcpp::Time &stamp, double &velocity_l, double &velocity_r) -> bool {
    const double target_time = stamp.seconds();
    for (size_t j = 0; j + 1 < odom_data.size(); j++) {
      const double t1 = odom_data[j].timestamp.seconds();
      const double t2 = odom_data[j + 1].timestamp.seconds();
      if (target_time < t1 || target_time > t2) {
        continue;
      }

      if (fabs(t2 - t1) < 1e-9) {
        velocity_l = odom_data[j].v_l;
        velocity_r = odom_data[j].v_r;
        return true;
      }

      const double alpha = (target_time - t1) / (t2 - t1);
      velocity_l = (1.0 - alpha) * odom_data[j].v_l + alpha * odom_data[j + 1].v_l;
      velocity_r = (1.0 - alpha) * odom_data[j].v_r + alpha * odom_data[j + 1].v_r;
      return true;
    }
    return false;
  };

  std::cout << '\n' << "Synchronzing progress: ";

  for (size_t i = 5; i < csm_results.size(); i++)
  {
    double velocity_start_l;
    double velocity_start_r;
    double velocity_end_l;
    double velocity_end_r;

    if (!interpolate_velocity(csm_results[i].start_t, velocity_start_l, velocity_start_r) ||
        !interpolate_velocity(csm_results[i].end_t, velocity_end_l, velocity_end_r)) {
      continue;
    }

    sync_data single_sync_data;
    single_sync_data.T = csm_results[i].T;
    single_sync_data.velocity_left = (velocity_start_l + velocity_end_l) / 2;
    single_sync_data.velocity_right = (velocity_start_r + velocity_end_r) / 2;
    single_sync_data.scan_match_results[0] = csm_results[i].scan_match_results[0];
    single_sync_data.scan_match_results[1] = csm_results[i].scan_match_results[1];
    single_sync_data.scan_match_results[2] = csm_results[i].scan_match_results[2];

    if(std::isnan(single_sync_data.velocity_left) || std::isnan(single_sync_data.velocity_right))
    {
      continue;
    }
    else sync_results.push_back(single_sync_data);

    int progress = ((float)i / (float)(csm_results.size())) * 100;

    std::cout.width(3);
    std::cout << progress << "%";
    std::cout << "\b\b\b\b";
  }
  std::cout << '\n' << std::endl;

  return;
}
