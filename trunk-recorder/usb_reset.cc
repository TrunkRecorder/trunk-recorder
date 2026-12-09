#include "usb_reset.h"

#include <boost/algorithm/string.hpp>
#include <sstream>
#include <vector>

#ifdef HAVE_LIBUSB
#include <libusb.h>
#endif

#ifdef HAVE_LIBUSB
namespace {

// librtlsdr's known_devices table: its device indexes count only these VID:PID pairs, in
// libusb enumeration order, so the same filter is needed to find device N.
const uint16_t rtlsdr_ids[][2] = {
    {0x0413, 0x6680},
    {0x0413, 0x6f0f},
    {0x0458, 0x707f},
    {0x0bda, 0x2832},
    {0x0bda, 0x2838},
    {0x0ccd, 0x00a9},
    {0x0ccd, 0x00b3},
    {0x0ccd, 0x00b4},
    {0x0ccd, 0x00b5},
    {0x0ccd, 0x00b7},
    {0x0ccd, 0x00b8},
    {0x0ccd, 0x00b9},
    {0x0ccd, 0x00c0},
    {0x0ccd, 0x00c6},
    {0x0ccd, 0x00d3},
    {0x0ccd, 0x00d7},
    {0x0ccd, 0x00e0},
    {0x1554, 0x5020},
    {0x15f4, 0x0131},
    {0x15f4, 0x0133},
    {0x185b, 0x0620},
    {0x185b, 0x0650},
    {0x185b, 0x0680},
    {0x1b80, 0xd393},
    {0x1b80, 0xd394},
    {0x1b80, 0xd395},
    {0x1b80, 0xd397},
    {0x1b80, 0xd398},
    {0x1b80, 0xd39d},
    {0x1b80, 0xd3a4},
    {0x1b80, 0xd3a8},
    {0x1b80, 0xd3af},
    {0x1b80, 0xd3b0},
    {0x1d19, 0x1101},
    {0x1d19, 0x1102},
    {0x1d19, 0x1103},
    {0x1d19, 0x1104},
    {0x1f4d, 0xa803},
    {0x1f4d, 0xb803},
    {0x1f4d, 0xc803},
    {0x1f4d, 0xd286},
    {0x1f4d, 0xd803},
};

bool is_rtlsdr(const libusb_device_descriptor &desc) {
  for (const auto &id : rtlsdr_ids) {
    if (desc.idVendor == id[0] && desc.idProduct == id[1]) {
      return true;
    }
  }
  return false;
}

std::string get_serial(libusb_device *dev, const libusb_device_descriptor &desc) {
  libusb_device_handle *handle = NULL;
  unsigned char serial[256] = {0};
  if (desc.iSerialNumber == 0 || libusb_open(dev, &handle) < 0) {
    return "";
  }
  int len = libusb_get_string_descriptor_ascii(handle, desc.iSerialNumber, serial, sizeof(serial) - 1);
  libusb_close(handle);
  return len > 0 ? std::string(reinterpret_cast<char *>(serial), len) : "";
}

std::string get_port_path(libusb_device *dev) {
  uint8_t ports[8];
  int count = libusb_get_port_numbers(dev, ports, sizeof(ports));
  std::ostringstream path;
  path << static_cast<int>(libusb_get_bus_number(dev));
  for (int i = 0; i < count; i++) {
    path << (i == 0 ? "-" : ".") << static_cast<int>(ports[i]);
  }
  return path.str();
}

} // namespace
#endif

bool usb_reset_rtlsdr(const std::string &osmosdr_args, std::string &message) {
  std::string rtl_arg;
  bool found = false;
  std::vector<std::string> args;
  boost::split(args, osmosdr_args, boost::is_any_of(","));
  for (std::string arg : args) {
    boost::trim(arg);
    std::string key = arg.substr(0, arg.find('='));
    if (key == "rtl") {
      found = true;
      rtl_arg = arg.find('=') == std::string::npos ? "" : arg.substr(arg.find('=') + 1);
    }
  }
  if (!found) {
    message = "device '" + osmosdr_args + "' is not an RTL-SDR";
    return false;
  }

#ifndef HAVE_LIBUSB
  message = "trunk-recorder was built without libusb";
  return false;
#else
  libusb_context *ctx = NULL;
  if (libusb_init(&ctx) < 0) {
    message = "libusb_init failed";
    return false;
  }

  libusb_device **list = NULL;
  ssize_t count = libusb_get_device_list(ctx, &list);
  std::vector<libusb_device *> rtl_devices;
  std::vector<libusb_device_descriptor> descriptors;
  for (ssize_t i = 0; i < count; i++) {
    libusb_device_descriptor desc;
    if (libusb_get_device_descriptor(list[i], &desc) == 0 && is_rtlsdr(desc)) {
      rtl_devices.push_back(list[i]);
      descriptors.push_back(desc);
    }
  }

  // Same order as gr-osmosdr: a serial number match first, then a numeric index.
  long index = -1;
  for (size_t i = 0; i < rtl_devices.size() && !rtl_arg.empty(); i++) {
    if (get_serial(rtl_devices[i], descriptors[i]) == rtl_arg) {
      index = i;
      break;
    }
  }
  if (index < 0) {
    if (rtl_arg.empty()) {
      index = 0;
    } else if (rtl_arg.find_first_not_of("0123456789") == std::string::npos && rtl_arg.size() < 10) {
      index = std::stol(rtl_arg);
    }
  }

  bool ok = false;
  if (index < 0 || index >= static_cast<long>(rtl_devices.size())) {
    message = "no RTL-SDR matches 'rtl=" + rtl_arg + "'";
  } else {
    libusb_device *dev = rtl_devices[index];
    std::string port_path = get_port_path(dev);
    libusb_device_handle *handle = NULL;
    int err = libusb_open(dev, &handle);
    if (err < 0) {
      message = "cannot open USB device " + port_path + ": " + libusb_error_name(err);
    } else {
      err = libusb_reset_device(handle);
      // LIBUSB_ERROR_NOT_FOUND means the device re-enumerated as part of the reset.
      ok = (err == 0 || err == LIBUSB_ERROR_NOT_FOUND);
      message = (ok ? "reset USB device " : "USB reset failed for ") + port_path + " (rtl=" + rtl_arg + ", index " + std::to_string(index) + ")" + (ok ? "" : std::string(": ") + libusb_error_name(err));
      libusb_close(handle);
    }
  }

  libusb_free_device_list(list, 1);
  libusb_exit(ctx);
  return ok;
#endif
}
