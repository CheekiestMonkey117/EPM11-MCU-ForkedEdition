# NOTE: the FPGA firmware that is compatible with this module
# is built with the '-t / --bus_test' command line argument
#
# That build puts 16 test registers on the bus at 0x100, 0x104 ... 0x13C
# (any other address reads 0xDEADBEEF).

import fpga

# Four of the test registers: the first, two in the middle, and the last.
ADDRESSES = (0x00000100, 0x00000110, 0x00000124, 0x0000013C)

# Between them these drive every data bit both high and low.
VALUES = (0xFFFFFFFF, 0xAAAAAAAA, 0x55555555, 0x0000FFFF, 0xFFFF0000, 0x8badf00d, 0x01234567, 0x00000000)

failures = 0
total = len(ADDRESSES) * len(VALUES)

print("\n\t------- Begin: EPM11 FPGA Bus Test -------\n")

print("|    Address   |     Write    |      Read    | Result |")
print("|--------------|--------------|--------------|--------|")
for address in ADDRESSES:
    for value in VALUES:
        fpga.write(value, address)          # write(data, addr)
        val = fpga.read(address)

        if val == value:
            result = "PASS"
        else:
            result = "FAIL"
            failures += 1

        print("|  0x{:08X}  |  0x{:08X}  |  0x{:08X}  |  {}  |".format(
            address, value, val, result))


# The same again as one batch: all 16 registers written, then read back.
ALL = [0x100 + 4 * i for i in range(16)]
DATA = [0xC0DE0000 + i for i in range(16)]
fpga.write(DATA, ALL)
batch_ok = fpga.read(ALL) == DATA
total += 1
if not batch_ok:
    failures += 1
print("\nBatch of 16 writes + 16 reads: {}".format("PASS" if batch_ok else "FAIL"))

print("\nSummary: {} of {} tests failed".format(failures, total))
