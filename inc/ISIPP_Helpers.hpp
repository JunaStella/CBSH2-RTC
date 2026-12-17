//
// Created by User on 11/23/2026.
//

#ifndef CBS_HELPERS_HPP
#define CBS_HELPERS_HPP
#include <list>

/**
 * Flattens a coord into a single integer
 *
 * @param row row coord to be flattened
 * @param col col coord to be flattened
 * @param num_cols total # of cols in the map
 * @return flattened value, row * num_cols + col
 */
int flattenCoord(int row, int col, int num_cols);

/**
 * Recover the row part of a flattened coord
 * @param flattened the flattened coordinate from flattenCoord
 * @param num_cols # of cols in the map
 * @return row of this flattened coord
 */
int getRow(int flattened, int num_cols);

/**
 * Recover the col part of a flattened coord
 * @param flattened the flattened coordinate from flattenCoord
 * @param num_cols # of cols in the map
 * @return col of this flattened coord
 */
int getCol(int flattened, int num_cols);

/**
 * Get the Manhattan distance between two flattened coordinates
 * @param cell1 first flattened coordinate
 * @param cell2 second flattened coordinate
 * @param num_cols # of cols in the map
 * @return Manhattan distance between the two coordinates
 */
int manhattanDistance(int cell1, int cell2, int num_cols);

/**
 * Get the adjacent cells of a given cell
 * @param cell the flattened coordinate of the cell
 * @param num_cols # of cols in the map
 * @param num_rows # of rows in the map
 * @return array of flattened coordinates of adjacent cells
 */
std::list<int> getAdjacentCells(int cell, int num_cols, int num_rows);

#endif //CBS_HELPERS_HPP
