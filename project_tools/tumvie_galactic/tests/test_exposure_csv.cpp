#include "utils/ExposureCsv.h"
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

int main(int argc, char **argv) {
  if (argc != 2)
    return 2;
  const std::string path = argv[1];
  {
    std::ofstream out(path);
    out << "\xEF\xBB\xBF# test\r\ntimestamp_ns,exposure_ns\r\n1143278858,99929\r\n";
  }
  auto values = ov_core::load_exposure_csv(path);
  if (values.size() != 1 || std::abs(values.at(1143278858) - 99929e-9) > 1e-12)
    return 1;
  for (const auto &bad : {"timestamp_ns,exposure_ns\n", "1,0\n", "1,5000\n1,6000\n",
                         "1oops,5000\n", "1,9999999999999999999999999\n", "1,2,3\n"}) {
    { std::ofstream out(path); out << bad; }
    try {
      ov_core::load_exposure_csv(path);
      std::cerr << "Accepted invalid CSV: " << bad;
      return 1;
    } catch (const std::exception &) {}
  }
  std::cout << "Exposure CSV parser checks passed\n";
}
