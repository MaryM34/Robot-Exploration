#include "ros/ros.h"
#include "std_msgs/String.h"
#include <sstream>
#include <iostream>
#include <string>
#include <vector>
#include "stdint.h"
#include "functions.h"


#include "geometry_msgs/TransformStamped.h"
#include <tf2_ros/transform_listener.h>
#include "nav_msgs/OccupancyGrid.h"
#include "geometry_msgs/PointStamped.h"
#include "std_msgs/Header.h"
#include "nav_msgs/MapMetaData.h"
#include "geometry_msgs/Point.h"
#include "visualization_msgs/Marker.h"
#include <tf/transform_listener.h>


nav_msgs::OccupancyGrid mapData;
geometry_msgs::PointStamped clickedpoint, start;
geometry_msgs::PointStamped exploration_goal;
visualization_msgs::Marker points;
int height,width, count = 0;
float resolution,Xstartx,Xstarty,init_map_x,init_map_y, origin_position_x, origin_position_y;
std::vector<std::vector<int>> occupancy_grid;
std::vector<int8_t> occupancy_data;


void mapCallBack(const nav_msgs::OccupancyGrid::ConstPtr& msg)
{

 // Odczytaj szerokość i wysokość mapy
    width = msg->info.width;
    height = msg->info.height;
    float origin_orientation_w = msg->info.origin.orientation.w;
    float origin_orientation_x = msg->info.origin.orientation.x;
    float origin_orientation_y = msg->info.origin.orientation.y;
    float origin_orientation_z = msg->info.origin.orientation.z;
    origin_position_x = msg->info.origin.position.x;
    origin_position_y = msg->info.origin.position.y;

    // Odczytaj rozdzielczość mapy (metry na piksel)
    resolution = msg->info.resolution;
    // Odczytaj dane o zajętości (0 - wolne, 100 - zajęte, -1 - nieznane)
    occupancy_data = msg->data;
    

    // Przekształć dane o zajętości na dwuwymiarowy wektor
    occupancy_grid.resize(height, std::vector<int>(width, 0));


    mapData=*msg;


    
}

void rvizCallBack(const geometry_msgs::PointStamped::ConstPtr& msg)
{ 

geometry_msgs::Point p;  
p.x=msg->point.x;
p.y=msg->point.y;
p.z=msg->point.z;

points.points.push_back(p);

}




int main(int argc, char** argv)
{
    ros::init(argc, argv, "BUG");
    ros::NodeHandle nh;

    std::string map_topic,base_frame_topic;

    std::string ns;
    ns=ros::this_node::getName();

    ros::param::param<std::string>(ns+"/map_topic", map_topic, "/map");
    
    ros::Subscriber sub= nh.subscribe(map_topic, 2 ,mapCallBack);	
    ros::Subscriber rviz_sub= nh.subscribe("/clicked_point", 2 ,rvizCallBack);	

    ros::Publisher targetspub = nh.advertise<geometry_msgs::PointStamped>("/detected_points", 10);
    ros::Publisher pub = nh.advertise<visualization_msgs::Marker>(ns+"_shapes", 10);


    ros::Rate rate(0.1); 

ros::Time start_time = ros::Time::now();
    // oczekiwanie na mape  
    while (ros::ok() && mapData.data.size() < 1 && (ros::Time::now() - start_time).toSec() < 400.0)
    {
        ros::spinOnce();
        ros::Duration(0.1).sleep();
    }

    if (mapData.data.size() < 1)
    {
        ROS_ERROR("Nie odebrano mapy w czasie.");
        return 1; // Wyjście z programu z kodem błędu
    }



points.header.frame_id=mapData.header.frame_id;
points.header.stamp=ros::Time(0);
	
points.ns= "markers";
points.id = 0;


points.type = points.POINTS;

//Set the marker action.  Options are ADD, DELETE, and new in ROS Indigo: 3 (DELETEALL)
points.action =points.ADD;
points.pose.orientation.w =1.0;
points.scale.x=0.3; 
points.scale.y=0.3; 


points.color.r = 255.0/255.0;
points.color.g = 0.0/255.0;
points.color.b = 0.0/255.0;
points.color.a=1.0;
points.lifetime = ros::Duration();

geometry_msgs::Point p;  


while(points.points.size()<5)
{
ros::spinOnce();

pub.publish(points) ;
}




std::vector<float> temp1;
temp1.push_back(points.points[0].x);
temp1.push_back(points.points[0].y);
	
std::vector<float> temp2; 
temp2.push_back(points.points[2].x);
temp2.push_back(points.points[0].y);


init_map_x=Norm(temp1,temp2);
temp1.clear();		temp2.clear();

temp1.push_back(points.points[0].x);
temp1.push_back(points.points[0].y);

temp2.push_back(points.points[0].x);
temp2.push_back(points.points[2].y);

init_map_y=Norm(temp1,temp2);
temp1.clear();		temp2.clear();

Xstartx=(points.points[0].x+points.points[2].x)*.5;
Xstarty=(points.points[0].y+points.points[2].y)*.5;





geometry_msgs::Point trans;
trans=points.points[4];
std::vector< std::vector<float>  > V; 
std::vector<float> xnew; 

points.points.clear();
pub.publish(points) ;

std::vector<float> frontiers;


// Main loop

while (ros::ok()){



    for (int i = 0; i < height; i++)
    {
        for (int j = 0; j < width; j++)
        {
            int occupancy_value = occupancy_grid[i][j];

            occupancy_grid[i][j] = occupancy_data[i * width + j];
           
        
            
            if (occupancy_value == 100){
                    float x = (i * resolution ) + origin_position_y;
                    float y = (j * resolution )+ origin_position_x;
                    exploration_goal.header.stamp=ros::Time(0);
                    exploration_goal.header.frame_id=mapData.header.frame_id;
                    exploration_goal.point.x=y; 
                    exploration_goal.point.y=x;
                    exploration_goal.point.z=0.0;
                        p.x=y; 
                        p.y=x; 
                        p.z=0.0;
                        points.points.push_back(p);
                        pub.publish(points) ;
                        targetspub.publish(exploration_goal);
                        points.points.clear();
                
            }  
            
        }
    }
    

ros::spinOnce();
rate.sleep();
}

return 0;

}