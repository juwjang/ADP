"""Emit a compiled GoogleTest from the Phase 1 dataclass without importing it."""
import ast
from pathlib import Path
import sys

source, output = map(Path, sys.argv[1:])
params = next(node for node in ast.parse(source.read_text()).body
              if isinstance(node, ast.ClassDef) and node.name == "MPPIParams")
fields = [field for field in params.body if isinstance(field, ast.AnnAssign)]
names = [field.target.id for field in fields]
lines = ['#include <gtest/gtest.h>', '#include <type_traits>',
         '#include "mppi_racer/params.hpp"', 'TEST(Parameters, Phase1Dataclass) {',
         '    mppi_racer::MPPIParams p;',
         # The decomposition also rejects additional C++-only fields.
         '    auto& [' + ', '.join(names) + '] = p;']
for field, name in zip(fields, names):
    cpp_type = {'float': 'double', 'int': 'int'}[field.annotation.id]
    value = ast.literal_eval(field.value)
    lines.append(f'    static_assert(std::is_same_v<decltype(p.{name}), {cpp_type}>);')
    lines.append(f'    EXPECT_EQ(p.{name}, {value!r}) << "{name}";')
lines.append('}')
output.write_text('\n'.join(lines) + '\n')
