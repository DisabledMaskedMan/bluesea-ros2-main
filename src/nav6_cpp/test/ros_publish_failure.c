/* Test only: fail completion publication without changing production protocols. */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rcutils/error_handling.h>
rcl_ret_t rcl_publish(const rcl_publisher_t *publisher, const void *message,
                      rmw_publisher_allocation_t *allocation) {
  const char *topic=rcl_publisher_get_topic_name(publisher);
  if(topic && (strstr(topic,"/roundtrip_done_topic") || !strcmp(topic,"/agv/navigation_status"))) {
    RCUTILS_SET_ERROR_MSG("isolated test: completion publish failed");
    return RCL_RET_ERROR;
  }
  typedef rcl_ret_t (*publish_fn)(const rcl_publisher_t *,const void *,rmw_publisher_allocation_t *);
  publish_fn real_publish=(publish_fn)dlsym(RTLD_NEXT,"rcl_publish");
  return real_publish(publisher,message,allocation);
}
