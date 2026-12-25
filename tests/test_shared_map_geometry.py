import math
import unittest
import numpy as np
from shared_map_geometry import Grid, rasterize, project_pair
from map_relations import se2, inverse


class RasterTests(unittest.TestCase):
    def test_identity_preserves_regions_and_occupied_wins(self):
        grid = Grid(.05,-2.,-2.,100,100)
        occ,free = project_pair({(20,30)}, {(20,30),(21,30)},grid,grid,se2())
        self.assertEqual(occ,{(20,30)}); self.assertEqual(free,{(21,30)})

    def test_rotated_square_keeps_all_positive_area_cells(self):
        grid = Grid(1.,0.,0.,10,10)
        m=se2(3.,2.,math.pi/4)
        occ = rasterize({(0,0)},grid,grid,m)
        self.assertEqual(occ,{(2,2),(3,2),(2,3),(3,3)})
        self.assertEqual(rasterize({(0,0)},grid,grid,m,free=True),set())

    def test_free_requires_full_area_and_deduplicates_input(self):
        grid = Grid(1.,0.,0.,10,10)
        matrix=se2(.5,0.,0.)
        self.assertFalse(rasterize([(0,0)]*10,grid,grid,matrix,free=True))
        self.assertEqual(rasterize({(0,0),(1,0)},grid,grid,matrix,free=True),{(1,0)})

    def test_different_resolutions_and_clipping(self):
        source=Grid(.5,0.,0.,4,4); target=Grid(1.,0.,0.,2,2)
        self.assertFalse(rasterize({(0,0)},source,target,se2(),free=True))
        self.assertEqual(rasterize({(0,0),(1,0),(0,1),(1,1)},source,target,se2(),free=True),{(0,0)})
        self.assertEqual(rasterize({(0,0)},target,source,se2()),{(0,0),(1,0),(0,1),(1,1)})
        self.assertFalse(rasterize({(0,0)},source,target,se2(-10.,0.)))

    def test_negative_origin_roundtrip_and_cell_center_validation(self):
        grid=Grid(.05,-3.,-4.,100,100)
        cells={(0,0),(60,70)}
        self.assertEqual(grid.cells(grid.center(c) for c in cells),cells)
        with self.assertRaises(ValueError):grid.cells([(float('nan'),0.)])
        with self.assertRaises(ValueError):grid.cells([(-3.,-4.)])
        with self.assertRaises(ValueError):grid.cells([(99.,0.)])
        self.assertEqual(rasterize(cells,grid,grid,se2()),cells)

    def test_union_of_rotated_free_patch_covers_its_interior(self):
        grid=Grid(.1,-3.,-3.,60,60)
        patch={(x,y) for x in range(20,40) for y in range(20,40)}
        projected=rasterize(patch,grid,grid,se2(yaw=.4),free=True)
        self.assertIn((30,30),projected)
        self.assertLess(len(projected),len(patch))
        self.assertGreater(len(projected),300)


if __name__=='__main__':unittest.main()
