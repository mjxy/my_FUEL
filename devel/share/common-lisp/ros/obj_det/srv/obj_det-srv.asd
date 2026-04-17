
(cl:in-package :asdf)

(defsystem "obj_det-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :geometry_msgs-msg
)
  :components ((:file "_package")
    (:file "RequestDecision" :depends-on ("_package_RequestDecision"))
    (:file "_package_RequestDecision" :depends-on ("_package"))
  ))