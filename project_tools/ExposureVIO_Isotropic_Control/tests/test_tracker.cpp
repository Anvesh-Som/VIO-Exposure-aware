#include "track/TrackKLT.h"
#include "cam/CamRadtan.h"
#include "feat/FeatureDatabase.h"
#include "feat/Feature.h"
#include <fstream>
#include <iomanip>
#include <map>

int main(int argc,char **argv) {
  if(argc!=2) return 2;
  cv::setNumThreads(1);cv::setRNGSeed(13);
  ov_core::Printer::setPrintLevel(ov_core::Printer::SILENT);
  auto camera=std::make_shared<ov_core::CamRadtan>(256,256);
  Eigen::Matrix<double,8,1> calibration;calibration<<180,180,128,128,0,0,0,0;camera->set_value(calibration);
  std::unordered_map<size_t,std::shared_ptr<ov_core::CamBase>> cameras{{0,camera}};
  ov_core::TrackKLT tracker(cameras,100,0,false,ov_core::TrackBase::NONE,8,4,4,8);
  cv::Mat sharp(256,256,CV_8U);cv::randu(sharp,0,255);cv::GaussianBlur(sharp,sharp,cv::Size(3,3),.7);
  for(int frame=0;frame<16;++frame) {
    ov_core::CameraData data;data.timestamp=.5+.02*frame;
    data.sensor_ids={0};data.masks={cv::Mat::zeros(256,256,CV_8U)};
    data.exposure_seconds=frame<3?.001:.025;
    for(int k=0;k<=180;++k){ov_core::ImuData imu;imu.timestamp=.2+.005*k;imu.wm=Eigen::Vector3d(0,1,0);imu.am.setZero();data.exposure_imu.push_back(imu);}
    cv::Mat image;cv::Mat transform=(cv::Mat_<double>(2,3)<<1,0,-1.4*frame,0,1,.3*frame);
    cv::warpAffine(sharp,image,transform,sharp.size(),cv::INTER_LINEAR,cv::BORDER_REFLECT);
    data.images={image};tracker.feed_new_camera(data);
  }
  std::map<size_t,std::shared_ptr<ov_core::Feature>> features;
  for(const auto &p:tracker.get_feature_database()->get_internal_data())features.insert(p);
  std::ofstream out(argv[1]);out<<std::setprecision(17);
  out<<"id,time,x,y,cxx,cxy,cyy\n";
  for(const auto &p:features){const auto &f=*p.second;
    for(size_t k=0;k<f.timestamps.at(0).size();++k){const auto &point=f.uvs.at(0)[k];const auto &cov=f.uv_covariances.at(0)[k];
      out<<p.first<<','<<f.timestamps.at(0)[k]<<','<<point(0)<<','<<point(1)<<','<<cov(0,0)<<','<<cov(0,1)<<','<<cov(1,1)<<'\n';
    }
  }
  return features.empty()?3:0;
}
