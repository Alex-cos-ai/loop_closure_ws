#include <iostream>
#include <fstream>
#include <vector>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::cout << "Usage: ./bin2pcd xxx.bin" << std::endl;
        return -1;
    }

    std::ifstream file(argv[1], std::ios::binary);

    if (!file.is_open()) {
        std::cerr << "Cannot open file!" << std::endl;
        return -1;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZI>
    );

    float point[4];

    while (file.read(reinterpret_cast<char*>(point), sizeof(point))) {
        pcl::PointXYZI p;
        p.x = point[0];
        p.y = point[1];
        p.z = point[2];
        p.intensity = point[3];

        cloud->push_back(p);
    }

    std::cout << "Loaded points: " << cloud->size() << std::endl;

    pcl::io::savePCDFileBinary("000000.pcd", *cloud);

    std::cout << "Saved: 000000.pcd" << std::endl;

    return 0;
}
