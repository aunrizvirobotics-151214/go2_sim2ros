#pragma once

#include <array>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace go2_policy::test
{

// The answer-key table in memory.
struct GoldenCsv
{
  std::unordered_map<std::string, std::size_t> col;  // column name -> position
  std::vector<std::vector<float>> rows;              // the numbers, row by row

  float get(std::size_t row, const std::string & name) const
  {
    return rows[row][col.at(name)];
  }
};

// Read the CSV file into a GoldenCsv.
// Remove a trailing '\r' (files written with Windows line endings, e.g. Python's csv module).
inline void stripCarriageReturn(std::string & line)
{
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
}
inline GoldenCsv loadGoldenCsv(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open " + path);
  }

  GoldenCsv csv;
  std::string line;
  std::string cell;

  std::getline(file, line);                          // first line: names
  stripCarriageReturn(line);
  std::stringstream header(line);
  for (std::size_t i = 0; std::getline(header, cell, ','); ++i) {
    csv.col[cell] = i;
  }

  while (std::getline(file, line)) {                 // other lines: numbers
    stripCarriageReturn(line);
    std::stringstream ss(line);
    std::vector<float> row;
    while (std::getline(ss, cell, ',')) {
      row.push_back(std::stof(cell));
    }
    csv.rows.push_back(row);
  }
  return csv;
}

// Collect columns prefix0 ... prefix(N-1) from one row, e.g. "q0".."q11".
template <std::size_t N>
std::array<float, N> pickPrefixed(const GoldenCsv & csv, std::size_t row, const std::string & prefix)
{
  std::array<float, N> out{};
  for (std::size_t i = 0; i < N; ++i) {
    out[i] = csv.get(row, prefix + std::to_string(i));
  }
  return out;
}

}  // namespace go2_policy::test