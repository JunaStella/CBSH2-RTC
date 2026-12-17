//
// Created by User on 11/23/2026.
//

#include "ISIPP_Helpers.hpp"

#include <cmath>

int flattenCoord(const int row, const int col, const int num_cols) {
    return row * num_cols + col;
}

int getRow(const int flattened, const int num_cols) {
    return flattened / num_cols;
}

int getCol(const int flattened, const int num_cols) {
    return flattened % num_cols;
}

int manhattanDistance(const int cell1, const int cell2, const int num_cols)
{
    const int row1 = getRow(cell1, num_cols);
    const int col1 = getCol(cell1, num_cols);
    const int row2 = getRow(cell2, num_cols);
    const int col2 = getCol(cell2, num_cols);
    return std::abs(row1 - row2) + std::abs(col1 - col2);
}

