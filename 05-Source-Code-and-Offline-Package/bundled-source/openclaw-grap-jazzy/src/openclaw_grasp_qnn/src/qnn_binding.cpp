#include <pybind11/pybind11.h>
#include <qrb_inference_manager.hpp>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace py = pybind11;
using qrb::inference_mgr::OutputTensor;
using qrb::inference_mgr::QrbInferenceManager;

PYBIND11_MODULE(_openclaw_qnn, module) {
  py::class_<QrbInferenceManager>(module, "Model")
      .def(py::init([](const std::string &context) {
        try {
          return std::make_unique<QrbInferenceManager>(context, "libQnnHtp.so");
        } catch (const std::exception &error) {
          throw std::runtime_error(context + ": " + error.what());
        }
      }))
      .def("execute", [](QrbInferenceManager &model, const py::bytes &input) {
        const auto *begin = reinterpret_cast<const uint8_t *>(PyBytes_AS_STRING(input.ptr()));
        const std::vector<uint8_t> bytes(begin, begin + PyBytes_GET_SIZE(input.ptr()));
        std::vector<OutputTensor> outputs;
        {
          py::gil_scoped_release release;
          if (!model.inference_execute(bytes)) {
            throw std::runtime_error("QIR inference_execute failed; see QIR runtime log");
          }
          outputs = model.get_output_tensors();
        }
        py::dict result;
        for (const auto &tensor : outputs) {
          const auto *data = reinterpret_cast<const char *>(tensor.output_tensor_data.data());
          result[py::str(tensor.output_tensor_name)] = py::bytes(data, tensor.output_tensor_data.size());
        }
        return result;
      });
}
