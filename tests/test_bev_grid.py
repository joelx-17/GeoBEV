import utils
from geobev.bev.bev_grid import BEVGrid, BEVCoordinateSystem


def test_coord():
    bev = BEVCoordinateSystem(xmin=0, xmax=50, ymin=0, ymax=30, resolution=0.1)
    print(f"Width: {bev.width} | Height: {bev.height}")
    bev_grid = BEVGrid(bev)
    point = (10.0, 15.0)

    pixel = bev.metric_to_pixel(*point)
    reconstructed = bev.pixel_to_metric(*pixel)
    print(f"Point: {point}")
    print(f"Pixel: {pixel}")
    print(f"Reconstructed: {reconstructed}")

    assert abs(point[0] - reconstructed[0]) < 0.1
    assert abs(point[1] - reconstructed[1]) < 0.1

    assert bev_grid.add_vehicle(*point)
    assert not bev_grid.add_vehicle(100.0, 100.0)
    print("=" * 10, "BEV grid test successfully passed", "=" * 10)


if __name__ == "__main__":
    test_coord()
