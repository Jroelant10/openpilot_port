// Runs PandaUsbHandle against a fake libusb, so unplugging the panda can be tested without hardware.
#include <cstring>
#include <iostream>

#include <libusb-1.0/libusb.h>

#include "selfdrive/pandad/panda_comms.h"

#define CHECK(x) do { if (!(x)) { std::cerr << "FAILED line " << __LINE__ << ": " #x "\n"; return 1; } } while (0)

static int next_err = 0;
static int short_by = 0;
static bool present = true;
static int transfers = 0, opened = 0;
static int fake;

extern "C" {
int LIBUSB_CALL libusb_init(libusb_context **ctx) { *ctx = (libusb_context *)&fake; return 0; }
void LIBUSB_CALL libusb_exit(libusb_context *) {}
const char *LIBUSB_CALL libusb_error_name(int) { return "fake"; }
ssize_t LIBUSB_CALL libusb_get_device_list(libusb_context *, libusb_device ***l) {
  static libusb_device *devs[] = {(libusb_device *)&fake, nullptr};
  *l = devs;
  return present ? 1 : 0;
}
void LIBUSB_CALL libusb_free_device_list(libusb_device **, int) {}
int LIBUSB_CALL libusb_get_device_descriptor(libusb_device *, libusb_device_descriptor *d) {
  *d = {};
  d->idVendor = 0x3801; d->idProduct = 0xddcc;
  return 0;
}
int LIBUSB_CALL libusb_open(libusb_device *, libusb_device_handle **h) { *h = (libusb_device_handle *)&fake; opened++; return 0; }
void LIBUSB_CALL libusb_close(libusb_device_handle *) { opened--; }
int LIBUSB_CALL libusb_get_string_descriptor_ascii(libusb_device_handle *, uint8_t, unsigned char *d, int) { memcpy(d, "serial", 6); return 6; }
int LIBUSB_CALL libusb_kernel_driver_active(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_detach_kernel_driver(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_set_configuration(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_claim_interface(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_release_interface(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_control_transfer(libusb_device_handle *, uint8_t, uint8_t, uint16_t, uint16_t, unsigned char *, uint16_t len, unsigned int) {
  transfers++;
  return next_err ? next_err : len;
}
int LIBUSB_CALL libusb_bulk_transfer(libusb_device_handle *, unsigned char, unsigned char *, int len, int *actual, unsigned int) {
  transfers++;
  *actual = len - short_by;
  return next_err;
}
}

int main() {
  unsigned char buf[64] = {};
  CHECK(PandaUsbHandle::list().size() == 1);
  CHECK(opened == 0);
  {
    PandaUsbHandle h("");
    CHECK(h.hw_serial == "serial");
    CHECK(h.control_read(0xd2, 0, 0, buf, 64) == 64);
    CHECK(h.bulk_write(3, buf, 64) == 64);

    // a timeout is not a disconnect
    next_err = LIBUSB_ERROR_TIMEOUT;
    short_by = 60;
    CHECK(h.bulk_read(0x81, buf, 64) == 4);
    CHECK(h.bulk_write(3, buf, 64) < 0);
    CHECK(h.connected);

    // partial write is an error
    next_err = 0;
    CHECK(h.bulk_write(3, buf, 64) < 0);
    short_by = 0;

    // unplugged: every call fails from then on, without touching libusb
    next_err = LIBUSB_ERROR_NO_DEVICE;
    CHECK(h.control_write(0xf3, 1, 0) < 0);
    CHECK(!h.connected);
    next_err = 0;
    int before = transfers;
    CHECK(h.control_read(0xd2, 0, 0, buf, 64) < 0);
    CHECK(h.bulk_write(3, buf, 64) < 0);
    CHECK(h.bulk_read(0x81, buf, 64) < 0);
    CHECK(transfers == before);
  }
  CHECK(opened == 0);

  present = false;
  bool threw = false;
  try { PandaUsbHandle h(""); } catch (std::exception &e) { threw = true; }
  CHECK(threw);
  std::cout << "all passed\n";
  return 0;
}
