#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to discover__msg__LidarScanPoints
/// 一整圈雷达点云，逐点携带真实角度和采样时间，不做栅格化。
///
/// 数组等长，按采样时间顺序排列：time_offset_us 单调递增；angles 为 ROS 约定
/// （逆时针为正，0 = 雷达 x 轴），顺时针雷达使 angles 递减并在 0/2π 处回绕。

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct LidarScanPoints {
    /// stamp 为本圈第一个点的采样时间
    pub header: std_msgs::msg::Header,

    /// MCU 圈序号，与 LIDAR_SCAN_SEGMENT.rev_seq 一致
    pub rev_seq: u32,

    /// 各数组长度，便于校验
    pub point_count: u32,

    /// 本圈周期
    pub scan_time: f32,

    /// 距离，无效点为 +inf
    pub ranges: Vec<f32>,

    /// 逐点角度，范围 [0, 2π)
    pub angles: Vec<f32>,

    /// 相对 header.stamp 的采样时间偏移，单调递增
    pub time_offset_us: Vec<u32>,

    /// 原始强度 0..255
    pub intensities: Vec<u8>,

}



impl Default for LidarScanPoints {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::LidarScanPoints::default())
  }
}

impl rosidl_runtime_rs::Message for LidarScanPoints {
  type RmwMsg = super::msg::rmw::LidarScanPoints;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        rev_seq: msg.rev_seq,
        point_count: msg.point_count,
        scan_time: msg.scan_time,
        ranges: msg.ranges.as_slice().into(),
        angles: msg.angles.as_slice().into(),
        time_offset_us: msg.time_offset_us.as_slice().into(),
        intensities: msg.intensities.as_slice().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      rev_seq: msg.rev_seq,
      point_count: msg.point_count,
      scan_time: msg.scan_time,
        ranges: msg.ranges.as_slice().into(),
        angles: msg.angles.as_slice().into(),
        time_offset_us: msg.time_offset_us.as_slice().into(),
        intensities: msg.intensities.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      rev_seq: msg.rev_seq,
      point_count: msg.point_count,
      scan_time: msg.scan_time,
      ranges: msg.ranges.into(),
      angles: msg.angles.into(),
      time_offset_us: msg.time_offset_us.into(),
      intensities: msg.intensities.into(),
    }
  }
}


// Corresponds to discover__msg__HmsFaultInfo
/// 一个 HMS 故障码的查询结果（hms_core 的 /hms/fault_lookup 服务返回）
/// 完整码格式 0xDDDDMMMMIIFFLL：domain(16) module(16) object(8) fault(8) level(8)

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HmsFaultInfo {
    /// 调用方遇到不认识的 status 取值，一律按"没查到"处理；以后可往后追加新状态
    /// 原样回传请求中的码
    pub code: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub status: u8,

    /// 以下仅 status == STATUS_OK 时有效，否则为空串
    pub domain_name: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub module_name: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub object_name: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fault_name: std::string::String,

    /// 英文，取自 hms-catalog
    pub meaning: std::string::String,

    /// 英文，取自 hms-catalog
    pub action: std::string::String,

}

impl HmsFaultInfo {
    /// 查到，以下名称和文案有效
    pub const STATUS_OK: u8 = 0;

    /// 码合法，但目录里没有
    pub const STATUS_UNKNOWN: u8 = 1;

    /// 码非法（保留位非零，或某段为 0）
    pub const STATUS_INVALID_CODE: u8 = 2;

}


impl Default for HmsFaultInfo {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::HmsFaultInfo::default())
  }
}

impl rosidl_runtime_rs::Message for HmsFaultInfo {
  type RmwMsg = super::msg::rmw::HmsFaultInfo;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        code: msg.code,
        status: msg.status,
        domain_name: msg.domain_name.as_str().into(),
        module_name: msg.module_name.as_str().into(),
        object_name: msg.object_name.as_str().into(),
        fault_name: msg.fault_name.as_str().into(),
        meaning: msg.meaning.as_str().into(),
        action: msg.action.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      code: msg.code,
      status: msg.status,
        domain_name: msg.domain_name.as_str().into(),
        module_name: msg.module_name.as_str().into(),
        object_name: msg.object_name.as_str().into(),
        fault_name: msg.fault_name.as_str().into(),
        meaning: msg.meaning.as_str().into(),
        action: msg.action.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      code: msg.code,
      status: msg.status,
      domain_name: msg.domain_name.to_string(),
      module_name: msg.module_name.to_string(),
      object_name: msg.object_name.to_string(),
      fault_name: msg.fault_name.to_string(),
      meaning: msg.meaning.to_string(),
      action: msg.action.to_string(),
    }
  }
}


