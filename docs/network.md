# Network (ROS_DOMAIN_ID)

The scripts set `ROS_DOMAIN_ID` to 30 (see `../scripts/env.sh`), and ROS 2 discovery
reaches your local network. On a shared network, give each person their own ID before
launching, so your simulations don't see each other:

```bash
export ROS_DOMAIN_ID=<0-101>
```
