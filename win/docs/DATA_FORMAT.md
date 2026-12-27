# V2 数据与协议
NRT2 magic / version=2；保留V1固定大端头结构、完整payload、源frame_index、SDK Frame_Time、源host monotonic、格式/宽高/标称fps和payload CRC32。类型 START=1 FRAME=2 END=3 ACK=4 STOP=5。V1/NRT1对V2明确不兼容。
START声明V2。FRAME sequence从0连续。接收端逐帧验证CRC、源序号和原始Metadata/IMU。整流SHA256按收到的完整原始payload顺序计算，END核对帧数/字节数/序号范围/SHA256及源端原样摘要。ACK字段 STREAM_TRANSPORT_INTEGRITY=PASS、frames、stream_sha256、SEGMENT_PERSISTENCE_INTEGRITY=SEPARATE、protocol_version=2，仅确认整流传输，绝不表示整流全部保存。
STOP带 {command: stop_stream}；源端独立读控制线程，SDK主循环受控结束，发送排空后END。不把中途选取片段冒充源端会话。
每个 segment_NNNN 含 raw_frames.bin（原始MJPEG串接）、raw_index.csv、segment_summary.json、recording_events.jsonl、checksums.sha256。Camera与IMU原始Metadata仍在未经重压缩的payload中。索引字段：ordinal,frame_index,sdk_frame_time_ns,host_receive_monotonic_ns,byte_offset,byte_length,fourcc,u_format,width,height,nominal_fps。ordinal和byte_offset在每段从0重置，源frame_index/时间戳不改。
summary保存首尾源帧/SDK时间/Camera ES EE/IMU覆盖范围、帧数、字节数、raw SHA256、原因、COMPLETE/PARTIAL。strict_validation.json为独立回读证据，不伪造 capture_summary。COMPLETE要求flush/fsync与SHA256/index读回通过；不代表跨重启持久化。磁盘硬故障时不能保证失败报告还能写入同一磁盘，应同时检查进程退出和launcher日志。
GUI只消费有界预览队列；全部帧经过单独有界lossless处理队列解码和选择性保存。该队列满即失败，绝不静默丢录制帧。显示帧数可以低于相机帧数。姿态仅IMU诊断，不是VIO。
