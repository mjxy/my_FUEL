
(cl:in-package :asdf)

(defsystem "obj_det-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :std_msgs-msg
)
  :components ((:file "_package")
    (:file "Target" :depends-on ("_package_Target"))
    (:file "_package_Target" :depends-on ("_package"))
    (:file "TargetArray" :depends-on ("_package_TargetArray"))
    (:file "_package_TargetArray" :depends-on ("_package"))
  ))