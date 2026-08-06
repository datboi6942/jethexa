from .trt_base import TrtEngine, softmax, pre_process


class TrtClassifier(TrtEngine):
    def predict(self, img):
        img_tensor = self._preprocess(img)
        raw = self._infer(img_tensor)
        return softmax(raw[0])
