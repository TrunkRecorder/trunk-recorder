#ifndef USB_RESET_H
#define USB_RESET_H

#include <string>

// Resets the RTL-SDR selected by an osmosdr device string ("rtl=<serial or index>", resolved
// the same way gr-osmosdr does). Returns false, with the reason in message, when the device
// is not an RTL-SDR, cannot be found, or trunk-recorder was built without libusb.
bool usb_reset_rtlsdr(const std::string &osmosdr_args, std::string &message);

#endif
