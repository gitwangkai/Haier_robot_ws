#!/usr/bin/env python3
"""QNN backend contracts for the person-following pipeline.

This file deliberately has no QNN SDK import.  The board-specific SDK,
context creation and tensor bindings belong in the two ``create_runtime`` /
``run`` methods below.  Keeping that code here prevents it from affecting the
working ONNX implementation.
"""
from pathlib import Path
import aidlite
import time

import cv2
import numpy as np


def initialize_interpreter(interpreter, attempts=15):
    for attempt in range(attempts):
        init_result = interpreter.init()
        load_result = interpreter.load_model() if init_result == 0 else init_result
        if init_result == 0 and load_result == 0:
            return
        print(f"QNN initialization retry {attempt + 1}/{attempts}: init={init_result}, load={load_result}", flush=True)
        time.sleep(1.0)
    raise RuntimeError(f"QNN initialization failed: init={init_result}, load={load_result}")




class QNNDetectorBackend:
    
    def __init__(self, model_path, verbose=False):
        self.input_shape = [[1,640,640,3]]
        self.output_shape = [[1,84,8400]]
        self.verbose = verbose

        self.model = aidlite.Model.create_instance(model_path)
        if self.model is None:
            print("Create model failed !")
            return
        self.model.set_model_properties(self.input_shape, aidlite.DataType.TYPE_FLOAT32, self.output_shape,
                                        aidlite.DataType.TYPE_FLOAT32)

        self.config = aidlite.Config.create_instance()
        if self.config is None:
            print("build_interpretper_from_model_and_config failed !")
            return

        self.config.implement_type = aidlite.ImplementType.TYPE_LOCAL
        self.config.framework_type = aidlite.FrameworkType.TYPE_QNN
        self.config.accelerate_type = aidlite.AccelerateType.TYPE_DSP
        self.config.is_quantify_model = 1

        self.interpreter = aidlite.InterpreterBuilder.build_interpretper_from_model_and_config(self.model, self.config)
        if self.interpreter is None:
            print("build_interpretper_from_model_and_config failed !")
            return

        initialize_interpreter(self.interpreter)

    def __del__(self):
        # Finalizers may run during interpreter shutdown, where a pending
        # KeyboardInterrupt can surface here; never let that print a traceback.
        interpreter = getattr(self, "interpreter", None)
        if interpreter is None:
            return
        try:
            interpreter.destory()
        except BaseException:
            pass

    def __call__(self, img):
        # Accept NHWC (preferred) or NCHW. ascontiguousarray is a no-op when the
        # caller already reuses a contiguous float32 buffer, whereas astype()
        # would copy ~5 MB every frame even if the layout already matched.
        if img.ndim == 4 and img.shape[-1] != 3:
            img = img.transpose(0, 2, 3, 1)
        self.interpreter.set_input_tensor(0, np.ascontiguousarray(img, dtype=np.float32))
        self.interpreter.invoke()
        qnn_out_0 = self.interpreter.get_output_tensor(0).reshape(self.output_shape[0])
        outputs = qnn_out_0
        return outputs

class QNNReIDBackend:
    def __init__(self, model_path, verbose=False):
        self.input_shape = [[5,256,128,3]]
        self.output_shape = [[5,512]]
        self.verbose = verbose

        self.model = aidlite.Model.create_instance(model_path)
        if self.model is None:
            print("Create model failed !")
            return
        self.model.set_model_properties(self.input_shape, aidlite.DataType.TYPE_FLOAT32, self.output_shape,
                                        aidlite.DataType.TYPE_FLOAT32)

        self.config = aidlite.Config.create_instance()
        if self.config is None:
            print("build_interpretper_from_model_and_config failed !")
            return

        self.config.implement_type = aidlite.ImplementType.TYPE_LOCAL
        self.config.framework_type = aidlite.FrameworkType.TYPE_QNN
        self.config.accelerate_type = aidlite.AccelerateType.TYPE_DSP
        self.config.is_quantify_model = 1

        self.interpreter = aidlite.InterpreterBuilder.build_interpretper_from_model_and_config(self.model, self.config)
        if self.interpreter is None:
            print("build_interpretper_from_model_and_config failed !")
            return

        initialize_interpreter(self.interpreter)

    def __del__(self):
        # See QNNDetectorBackend.__del__: never raise from a finalizer.
        interpreter = getattr(self, "interpreter", None)
        if interpreter is None:
            return
        try:
            interpreter.destory()
        except BaseException:
            pass

    def __call__(self, img):
        # See QNNDetectorBackend.__call__: NHWC in, no per-frame copy.
        if img.ndim == 4 and img.shape[-1] != 3:
            img = img.transpose(0, 2, 3, 1)
        self.interpreter.set_input_tensor(0, np.ascontiguousarray(img, dtype=np.float32))
        self.interpreter.invoke()
        qnn_out_0 = self.interpreter.get_output_tensor(0).reshape(self.output_shape[0])
        outputs = qnn_out_0
        return outputs
