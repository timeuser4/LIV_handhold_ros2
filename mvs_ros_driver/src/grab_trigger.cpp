#include "MvCameraControl.h"
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <thread>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ipc.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <csignal>
#include <atomic>

using namespace std;

struct time_stamp {
  int64_t high;
  int64_t low;
};
time_stamp *pointt;

enum PixelFormat : unsigned int {
  RGB8 = 0x02180014,
  BayerRG8 = 0x01080009,
  BayerRG12Packed = 0x010C002B,
  BayerGB12Packed = 0x010C002C,
  BayerGB8 = 0x0108000A
};

std::string ExposureAutoStr[3] = {"Off", "Once", "Continues"};
std::string GammaSlectorStr[3] = {"User", "sRGB", "Off"};
std::string GainAutoStr[3] = {"Off", "Once", "Continues"};

static std::atomic<bool> exit_flag{false};

static void SignalHandler(int signal) {
  if (signal == SIGINT) {
    fprintf(stderr, "\nReceived Ctrl+C, exiting...\n");
    exit_flag = true;
  }
}

static void SetupSignalHandler(void) {
  struct sigaction sigIntHandler;
  sigIntHandler.sa_handler = SignalHandler;
  sigemptyset(&sigIntHandler.sa_mask);
  sigIntHandler.sa_flags = 0;
  sigaction(SIGINT, &sigIntHandler, NULL);
}



bool PrintDeviceInfo(MV_CC_DEVICE_INFO* pstMVDevInfo)
{
  if (NULL == pstMVDevInfo) {
    printf("The Pointer of pstMVDevInfo is NULL!\n");
    return false;
  }
  if (pstMVDevInfo->nTLayerType == MV_GIGE_DEVICE) {
    int nIp1 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0xff000000) >> 24);
    int nIp2 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x00ff0000) >> 16);
    int nIp3 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x0000ff00) >> 8);
    int nIp4 = (pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x000000ff);
    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chModelName);
    printf("CurrentIp: %d.%d.%d.%d\n", nIp1, nIp2, nIp3, nIp4);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chSerialNumber);
  }
  else if (pstMVDevInfo->nTLayerType == MV_USB_DEVICE) {
    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chModelName);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chSerialNumber);
  }
  else {
    printf("Not support.\n");
  }
  return true;
}

void setParams(void *handle, const std::string &params_file, rclcpp::Logger logger) {
  cv::FileStorage Params(params_file, cv::FileStorage::READ);
  if (!Params.isOpened()) {
    RCLCPP_ERROR(logger, "Failed to open settings file at: %s", params_file.c_str());
    exit(-1);
  }
  float image_scale = Params["image_scale"];
  if (image_scale < 0.1) image_scale = 1;
  int ExposureTimeLower = Params["AutoExposureTimeLower"];
  int ExposureTimeUpper = Params["AutoExposureTimeUpper"];
  int ExposureTime = Params["ExposureTime"];
  int ExposureAutoMode = Params["ExposureAutoMode"];
  int GainAuto = Params["GainAuto"];
  float Gain = Params["Gain"];
  float Gamma = Params["Gamma"];
  int GammaSlector = Params["GammaSelector"];
  int nRet;

  nRet = MV_CC_SetExposureAutoMode(handle, ExposureAutoMode);
  std::string msg = "Set ExposureAutoMode: " + ExposureAutoStr[ExposureAutoMode];
  if (MV_OK == nRet) {
    RCLCPP_INFO(logger, "%s", msg.c_str());
  } else {
    if(ExposureAutoMode == 2) {
      RCLCPP_WARN(logger, "Fail to set Exposure Auto Mode to Continues");
    } else {
      RCLCPP_INFO(logger, "%s", msg.c_str());
    }
  }

  if (ExposureAutoMode == 2) {
    nRet = MV_CC_SetAutoExposureTimeLower(handle, ExposureTimeLower);
    if (MV_OK == nRet) {
      RCLCPP_INFO(logger, "Set Exposure Time Lower: %d us", ExposureTimeLower);
    } else {
      RCLCPP_ERROR(logger, "Fail to set Exposure Time Lower");
    }
    nRet = MV_CC_SetAutoExposureTimeUpper(handle, ExposureTimeUpper);
    if (MV_OK == nRet) {
      RCLCPP_INFO(logger, "Set Exposure Time Upper: %d us", ExposureTimeUpper);
    } else {
      RCLCPP_ERROR(logger, "Fail to set Exposure Time Upper");
    }
  }

  if (ExposureAutoMode == 0) {
    nRet = MV_CC_SetExposureTime(handle, ExposureTime);
    if (MV_OK == nRet) {
      RCLCPP_INFO(logger, "Set Exposure Time: %d us", ExposureTime);
    } else {
      RCLCPP_ERROR(logger, "Fail to set Exposure Time");
    }
  }

  nRet = MV_CC_SetEnumValue(handle, "GainAuto", GainAuto);
  if (MV_OK == nRet) {
    RCLCPP_INFO(logger, "Set Gain Auto: %s", GainAutoStr[GainAuto].c_str());
  } else {
    RCLCPP_ERROR(logger, "Fail to set Gain auto mode");
  }

  if (GainAuto == 0) {
    nRet = MV_CC_SetGain(handle, Gain);
    if (MV_OK == nRet) {
      RCLCPP_INFO(logger, "Set Gain: %f", Gain);
    } else {
      RCLCPP_ERROR(logger, "Fail to set Gain");
    }
  }

  nRet = MV_CC_SetGammaSelector(handle, GammaSlector);
  if (MV_OK == nRet) {
    RCLCPP_INFO(logger, "Set GammaSlector: %s", GammaSlectorStr[GammaSlector].c_str());
  } else {
    RCLCPP_ERROR(logger, "Fail to set GammaSlector");
  }

  nRet = MV_CC_SetGamma(handle, Gamma);
  if (MV_OK == nRet) {
    RCLCPP_INFO(logger, "Set Gamma: %f", Gamma);
  } else {
    RCLCPP_ERROR(logger, "Fail to set Gamma");
  }
}

//------------------------------------------------------------------------------
// GrabThread: runs the camera grabbing loop
//------------------------------------------------------------------------------
static void GrabThread(
    void *handle,
    float image_scale,
    bool trigger_enable,
    rclcpp::Logger logger,
    image_transport::Publisher pub)
{
  int nRet = MV_OK;
  std::vector<PixelFormat> PIXEL_FORMAT = { RGB8, BayerRG8, BayerRG12Packed, BayerGB12Packed, BayerGB8 };

  MVCC_INTVALUE stParam;
  memset(&stParam, 0, sizeof(MVCC_INTVALUE));
  nRet = MV_CC_GetIntValue(handle, "PayloadSize", &stParam);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "Get PayloadSize fail! nRet [0x%x]", nRet);
    return;
  }

  MV_FRAME_OUT_INFO_EX stImageInfo = {0};
  MV_CC_PIXEL_CONVERT_PARAM stConvertParam = {0};

  unsigned char* pData = (unsigned char *)malloc(sizeof(unsigned char) * stParam.nCurValue * 3);
  unsigned char* pDataForBGR = (unsigned char*)malloc(sizeof(unsigned char) * stParam.nCurValue * 3);

  if (pData == nullptr || pDataForBGR == nullptr) {
    RCLCPP_ERROR(logger, "Memory allocation failed!");
    if (pData) free(pData);
    if (pDataForBGR) free(pDataForBGR);
    return;
  }

  while (!exit_flag && rclcpp::ok()) {
    nRet = MV_CC_GetOneFrameTimeout(handle, pData, stParam.nCurValue * 3, &stImageInfo, 1000);
    if (nRet == MV_OK) {
      rclcpp::Time rcv_time;
      if (trigger_enable && pointt != MAP_FAILED && pointt->low != 0) {
        // Use shared-memory LiDAR PPS timestamp for hardware sync
        rcv_time = rclcpp::Time(pointt->low);
      } else {
        rcv_time = rclcpp::Clock().now();
      }

      stConvertParam.nWidth = stImageInfo.nWidth;
      stConvertParam.nHeight = stImageInfo.nHeight;
      stConvertParam.pSrcData = pData;
      stConvertParam.nSrcDataLen = stParam.nCurValue * 3;
      stConvertParam.enSrcPixelType = stImageInfo.enPixelType;
      stConvertParam.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
      stConvertParam.pDstBuffer = pDataForBGR;
      stConvertParam.nDstBufferSize = stParam.nCurValue * 3;

      nRet = MV_CC_ConvertPixelType(handle, &stConvertParam);
      if (MV_OK != nRet) {
        RCLCPP_WARN(logger, "MV_CC_ConvertPixelType failed! nRet [%x], skipping this frame", nRet);
        continue;
      }

      cv::Mat srcImage;
      srcImage = cv::Mat(stImageInfo.nHeight, stImageInfo.nWidth, CV_8UC3, pDataForBGR);

      if (image_scale > 0.0) {
        cv::resize(srcImage, srcImage,
                   cv::Size(srcImage.cols * image_scale, srcImage.rows * image_scale),
                   cv::INTER_LINEAR);
      } else {
        RCLCPP_WARN(logger, "Invalid image_scale: %f. Skipping resize.", image_scale);
      }

      auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "rgb8", srcImage).toImageMsg();
      msg->header.stamp = rcv_time;
      pub.publish(msg);
    }
  }

  if (pData) { free(pData); pData = nullptr; }
  if (pDataForBGR) { free(pDataForBGR); pDataForBGR = nullptr; }

  RCLCPP_INFO(logger, "Grab thread exited.");
}

//------------------------------------------------------------------------------
// Main
//------------------------------------------------------------------------------
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  if (argc < 2) {
    RCLCPP_ERROR(rclcpp::get_logger("mvs_trigger"), "Usage: grabImgWithTrigger <config.yaml>");
    return -1;
  }

  std::string params_file = std::string(argv[1]);

  // Build a minimal node for image transport + logging
  auto node = std::make_shared<rclcpp::Node>("mvs_trigger");
  auto logger = node->get_logger();
  image_transport::ImageTransport it(node);

  cv::FileStorage Params(params_file, cv::FileStorage::READ);
  if (!Params.isOpened()) {
    RCLCPP_ERROR(logger, "Failed to open settings file at: %s", params_file.c_str());
    return -1;
  }

  int trigger_enable = Params["TriggerEnable"];
  std::string expect_serial_number = Params["SerialNumber"];
  std::string pub_topic = Params["TopicName"];
  int pixel_format_idx = Params["PixelFormat"];
  float image_scale = Params["image_scale"];
  if (image_scale < 0.1) image_scale = 1.0;

  image_transport::Publisher pub = it.advertise(pub_topic, 1);

  // Open shared memory for LiDAR timestamp sync
  const char *user_name = getlogin();
  std::string path_for_time_stamp = "/home/" + std::string(user_name) + "/timeshare";
  const char *shared_file_name = path_for_time_stamp.c_str();

  int fd = open(shared_file_name, O_RDWR);
  if (fd == -1) {
    RCLCPP_WARN(logger, "Cannot open timeshare at %s, using ROS time fallback", shared_file_name);
    pointt = (time_stamp *)MAP_FAILED;
  } else {
    pointt = (time_stamp *)mmap(NULL, sizeof(time_stamp), PROT_READ | PROT_WRITE,
                                MAP_SHARED, fd, 0);
  }

  SetupSignalHandler();
  RCLCPP_INFO(logger, "Starting MVS camera driver (ROS2)...");

  // Enumerate devices
  int nRet = MV_OK;
  void *handle = NULL;
  MV_CC_DEVICE_INFO_LIST stDeviceList;
  memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

  nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_EnumDevices fail! nRet [%x]", nRet);
    return -1;
  }

  if (stDeviceList.nDeviceNum > 0) {
    for (int i = 0; i < stDeviceList.nDeviceNum; i++) {
      printf("[device %d]:\n", i);
      MV_CC_DEVICE_INFO* pDeviceInfo = stDeviceList.pDeviceInfo[i];
      if (pDeviceInfo == NULL) {
        RCLCPP_ERROR(logger, "Device info is NULL for device %d", i);
        return -1;
      }
      PrintDeviceInfo(pDeviceInfo);
    }
  } else {
    RCLCPP_ERROR(logger, "Find No Devices!");
    return -1;
  }

  // Match by serial number (multi-camera support)
  bool find_expect_camera = false;
  unsigned int nIndex = 0;

  if (stDeviceList.nDeviceNum > 1) {
    if (expect_serial_number.empty()) {
      RCLCPP_ERROR(logger, "Expected serial number is empty!");
      return -1;
    }
    for (int i = 0; i < stDeviceList.nDeviceNum; i++) {
      if (stDeviceList.pDeviceInfo[i] == NULL) {
        RCLCPP_ERROR(logger, "Device info is NULL for device %d", i);
        continue;
      }

      std::string serial_number;
      if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_USB_DEVICE) {
        serial_number =
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo.chSerialNumber);
      } else if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_GIGE_DEVICE) {
        serial_number =
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.chSerialNumber);
      } else {
        RCLCPP_WARN(logger, "Unknown device type!");
        continue;
      }
      if (serial_number.empty()) {
        RCLCPP_WARN(logger, "Serial number is empty for device %d", i);
        continue;
      }
      if (expect_serial_number == serial_number) {
        find_expect_camera = true;
        nIndex = i;
        break;
      }
    }
    if (!find_expect_camera) {
      RCLCPP_ERROR(logger, "Can not find the camera with serial number %s",
                   expect_serial_number.c_str());
      return -1;
    }
  } else {
    nIndex = 0;
  }

  // Create handle and open device
  nRet = MV_CC_CreateHandle(&handle, stDeviceList.pDeviceInfo[nIndex]);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_CreateHandle fail! nRet [%x]", nRet);
    return -1;
  }

  nRet = MV_CC_OpenDevice(handle);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_OpenDevice fail! nRet [%x]", nRet);
    return -1;
  }

  nRet = MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", false);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "set AcquisitionFrameRateEnable fail! nRet [%x]", nRet);
    return -1;
  }

  std::vector<PixelFormat> PIXEL_FORMAT = { RGB8, BayerRG8, BayerRG12Packed, BayerGB12Packed, BayerGB8 };
  nRet = MV_CC_SetEnumValue(handle, "PixelFormat", PIXEL_FORMAT[pixel_format_idx]);
  if (nRet != MV_OK) {
    RCLCPP_ERROR(logger, "Pixel setting cant work.");
    return -1;
  }

  setParams(handle, params_file, logger);

  nRet = MV_CC_SetEnumValue(handle, "TriggerMode", trigger_enable);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_SetTriggerMode fail! nRet [%x]", nRet);
    return -1;
  }

  nRet = MV_CC_SetEnumValue(handle, "TriggerSource", MV_TRIGGER_SOURCE_LINE0);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_SetTriggerSource fail! nRet [%x]", nRet);
    return -1;
  }

  RCLCPP_INFO(logger, "Finish all params set! Start grabbing...");

  nRet = MV_CC_StartGrabbing(handle);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "Start Grabbing fail.");
    return -1;
  }

  // Launch grab thread
  std::thread grab_thread(GrabThread, handle, image_scale,
                          static_cast<bool>(trigger_enable), logger, pub);

  // Spin until exit
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  while (!exit_flag && rclcpp::ok()) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  grab_thread.join();
  RCLCPP_INFO(logger, "Worker thread joined.");

  // Cleanup
  nRet = MV_CC_StopGrabbing(handle);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_StopGrabbing fail! nRet [%x]", nRet);
  }

  nRet = MV_CC_CloseDevice(handle);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_CloseDevice fail! nRet [%x]", nRet);
  }

  nRet = MV_CC_DestroyHandle(handle);
  if (MV_OK != nRet) {
    RCLCPP_ERROR(logger, "MV_CC_DestroyHandle fail! nRet [%x]", nRet);
  }

  if (pointt != MAP_FAILED) {
    munmap(pointt, sizeof(time_stamp));
  }

  rclcpp::shutdown();
  return 0;
}
