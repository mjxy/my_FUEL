;; Auto-generated. Do not edit!


(when (boundp 'obj_det::TargetArray)
  (if (not (find-package "OBJ_DET"))
    (make-package "OBJ_DET"))
  (shadow 'TargetArray (find-package "OBJ_DET")))
(unless (find-package "OBJ_DET::TARGETARRAY")
  (make-package "OBJ_DET::TARGETARRAY"))

(in-package "ROS")
;;//! \htmlinclude TargetArray.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass obj_det::TargetArray
  :super ros::object
  :slots (_header _targets ))

(defmethod obj_det::TargetArray
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:targets __targets) ())
    )
   (send-super :init)
   (setq _header __header)
   (setq _targets __targets)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:targets
   (&rest __targets)
   (if (keywordp (car __targets))
       (send* _targets __targets)
     (progn
       (if __targets (setq _targets (car __targets)))
       _targets)))
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; obj_det/Target[] _targets
    (apply #'+ (send-all _targets :serialization-length)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; obj_det/Target[] _targets
     (write-long (length _targets) s)
     (dolist (elem _targets)
       (send elem :serialize s)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; obj_det/Target[] _targets
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _targets (let (r) (dotimes (i n) (push (instance obj_det::Target :init) r)) r))
     (dolist (elem- _targets)
     (send elem- :deserialize buf ptr-) (incf ptr- (send elem- :serialization-length))
     ))
   ;;
   self)
  )

(setf (get obj_det::TargetArray :md5sum-) "c63b8372c8d71a981c8e519f6885ada5")
(setf (get obj_det::TargetArray :datatype-) "obj_det/TargetArray")
(setf (get obj_det::TargetArray :definition-)
      "# Array of Target instances
# Used to publish the fact_table

Header header
Target[] targets

================================================================================
MSG: std_msgs/Header
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data 
# in a particular coordinate frame.
# 
# sequence ID: consecutively increasing ID 
uint32 seq
#Two-integer timestamp that is expressed as:
# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
# time-handling sugar is provided by the client library
time stamp
#Frame this data is associated with
string frame_id

================================================================================
MSG: obj_det/Target
# Target instance message
# Represents a detected target object instance

int32 instance_id          # Instance ID
float64[3] position        # Position [x, y, z] in world frame
bool is_valid              # false = CANDIDATE, true = VALID

")



(provide :obj_det/TargetArray "c63b8372c8d71a981c8e519f6885ada5")


